#include "debug.h"
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <stdarg.h>

/* --- NTC --- */
#define NTC_ADC_CHANNEL ADC_Channel_0
#define NTC_VCC 3.30f
#define NTC_R_FIJA 5100.0f // Divisor real: 5.1k
#define NTC_RO 100000.0f
#define NTC_TO 298.15f
#define NTC_BETA 3950.0f
#define ADC_MAX 4095.0f
#define EMA_ALPHA 0.20f // tau aprox 50 ms

/* --- Validacion de la muestra --- */
#define TEMP_MIN_VALID -40.0f
#define TEMP_MAX_VALID 300.0f
#define MAX_DELTA_PER_SAMPLE 5.0f // 500 C/s: fisicamente imposible
#define REJECT_THRESHOLD 20		  // 200 ms de datos malos = sensor invalido

/* --- PID (ganancias validadas en planta real) --- */
#define PID_KP 0.2580f
#define PID_KI 0.00161f
#define PID_KD 0.0000f
#define PID_OUT_MIN 0.0f
#define PID_OUT_MAX 100.0f
#define PID_DT_MIN 0.001f	  // dt acotado por abajo
#define PID_DT_MAX 0.100f	  // dt acotado por arriba
#define DERIV_EMA_ALPHA 0.30f // deriv_filt = 0.7*deriv_filt + 0.3*deriv

/* --- Setpoint / seguridad --- */
#define SETPOINT_MIN 0.0f
#define SETPOINT_MAX 200.0f
#define SETPOINT_INITIAL 100.0f
#define MAX_TEMP_SEGURA 200.0f
#define NAN_TIMEOUT_MS 5000 // 5 s sin lecturas validas -> duty 0

/* --- Umbrales de cambio --- */
#define MEAS_EPS 0.10f
#define REF_EPS 0.01f

/* --- SSR --- */
#define SSR_PORT GPIOA
#define SSR_PIN GPIO_Pin_2

/* --- Tiempos --- */
#define PERIODO_SENSADO_MS 10
#define PERIODO_ACTUACION_MS 10
#define VENTANA_MS 500
#define RX_POLL_MS 10
#define CONTROL_TIMEOUT_MS 1250
#define LOG_BUF_SIZE 64

/* --- Tareas --- */
#define SENSADO_PRIO 2
#define SENSADO_STK 256
#define CONTROL_PRIO 3
#define CONTROL_STK 384
#define SERIAL_PRIO 1
#define SERIAL_STK 256
#define ACTUADOR_PRIO 2
#define ACTUADOR_STK 256
#define PRINT_PRIO 1
#define PRINT_STK 256

typedef struct
{
	uint16_t raw;
	float celsius;
} temp_sample_t;

static QueueHandle_t q_temp;
static QueueHandle_t q_setpoint;
static QueueHandle_t q_power;
static QueueHandle_t q_print;

typedef struct
{
	float kp, ki, kd;
	float integral;
	float prev_meas;
	float deriv_filt;
	uint8_t init;
	float out_min, out_max;
} pid_ctx_t;

/* -------------------- Funciones puras (sin RTOS) -------------------- */

static void ssr_init(void)
{
	GPIO_InitTypeDef g = {0};
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);
	g.GPIO_Pin = SSR_PIN;
	g.GPIO_Mode = GPIO_Mode_Out_PP;
	g.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(SSR_PORT, &g);
	GPIO_ResetBits(SSR_PORT, SSR_PIN);
}

static void ssr_write(int on)
{
	if (on)
		GPIO_SetBits(SSR_PORT, SSR_PIN);
	else
		GPIO_ResetBits(SSR_PORT, SSR_PIN);
}

static void adc_init(void)
{
	GPIO_InitTypeDef g = {0};
	ADC_InitTypeDef a = {0};

	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_ADC1, ENABLE);
	RCC_ADCCLKConfig(RCC_PCLK2_Div8);

	g.GPIO_Pin = GPIO_Pin_0;
	g.GPIO_Mode = GPIO_Mode_AIN;
	GPIO_Init(GPIOA, &g);

	ADC_DeInit(ADC1);
	a.ADC_Mode = ADC_Mode_Independent;
	a.ADC_ScanConvMode = DISABLE;
	a.ADC_ContinuousConvMode = DISABLE;
	a.ADC_ExternalTrigConv = ADC_ExternalTrigConv_None;
	a.ADC_DataAlign = ADC_DataAlign_Right;
	a.ADC_NbrOfChannel = 1;
	ADC_Init(ADC1, &a);
	ADC_Cmd(ADC1, ENABLE);

	ADC_ResetCalibration(ADC1);
	while (ADC_GetResetCalibrationStatus(ADC1))
		;
	ADC_StartCalibration(ADC1);
	while (ADC_GetCalibrationStatus(ADC1))
		;
}

static uint16_t adc_read_one(uint8_t ch)
{
	ADC_RegularChannelConfig(ADC1, ch, 1, ADC_SampleTime_55Cycles5);
	ADC_SoftwareStartConvCmd(ADC1, ENABLE);
	while (!ADC_GetFlagStatus(ADC1, ADC_FLAG_EOC))
		;
	return ADC_GetConversionValue(ADC1);
}

/* Mediana de 5 muestras: descarta picos aislados por ruido del SSR */
static uint16_t adc_read_median5(uint8_t ch)
{
	uint16_t v[5];
	for (int i = 0; i < 5; i++)
		v[i] = adc_read_one(ch);

	for (int i = 1; i < 5; i++)
	{
		uint16_t key = v[i];
		int j = i - 1;
		while (j >= 0 && v[j] > key)
		{
			v[j + 1] = v[j];
			j--;
		}
		v[j + 1] = key;
	}
	return v[2];
}

static float ntc_raw_to_celsius(uint16_t raw)
{
	float v = (float)raw * NTC_VCC / ADC_MAX;
	if (v <= 0.0f || v >= NTC_VCC)
		return NAN;
	float r = NTC_R_FIJA * v / (NTC_VCC - v);
	if (r <= 0.0f || !isfinite(r))
		return NAN;
	float tk = 1.0f / ((1.0f / NTC_TO) + (logf(r / NTC_RO) / NTC_BETA));
	return tk - 273.15f;
}

static void pid_init(pid_ctx_t *p, float kp, float ki, float kd, float omin, float omax)
{
	p->kp = kp;
	p->ki = ki;
	p->kd = kd;
	p->integral = 0.0f;
	p->prev_meas = 0.0f;
	p->deriv_filt = 0.0f;
	p->init = 0;
	p->out_min = omin;
	p->out_max = omax;
}

static void pid_reset(pid_ctx_t *p)
{
	p->integral = 0.0f;
	p->prev_meas = 0.0f;
	p->deriv_filt = 0.0f;
	p->init = 0;
}

/* PID paralelo con derivada sobre medicion, filtro EMA en derivada y anti-windup back-calculation */
static float pid_compute(pid_ctx_t *p, float sp, float pv, float dt)
{
	if (!p->init)
	{
		p->prev_meas = pv;
		p->init = 1;
		return 0.0f;
	}

	if (dt < PID_DT_MIN)
		dt = PID_DT_MIN;
	if (dt > PID_DT_MAX)
		dt = PID_DT_MAX;

	float err = sp - pv;

	p->integral += err * dt; // Integracion normal

	float deriv = -(pv - p->prev_meas) / dt;											// Derivada sobre medicion (evita derivative kick)
	p->deriv_filt = (1.0f - DERIV_EMA_ALPHA) * p->deriv_filt + DERIV_EMA_ALPHA * deriv; // Filtro EMA sobre derivada

	float out_raw = p->kp * err + p->ki * p->integral + p->kd * p->deriv_filt;

	float out = out_raw;
	if (out > p->out_max)
		out = p->out_max;
	if (out < p->out_min)
		out = p->out_min;

	if (out != out_raw && p->ki != 0.0f)
	{ // Anti-windup por back-calculation
		p->integral = (out - p->kp * err - p->kd * p->deriv_filt) / p->ki;
	}

	p->prev_meas = pv;
	return out;
}

static int parse_float(const char *s, float *out)
{
	int neg = 0;
	if (*s == '-')
	{
		neg = 1;
		s++;
	}
	else if (*s == '+')
	{
		s++;
	}
	if (*s < '0' || *s > '9')
		return 0;

	float ip = 0.0f;
	while (*s >= '0' && *s <= '9')
	{
		ip = ip * 10.0f + (float)(*s - '0');
		s++;
	}

	float fp = 0.0f, div = 1.0f;
	if (*s == '.')
	{
		s++;
		while (*s >= '0' && *s <= '9')
		{
			fp = fp * 10.0f + (float)(*s - '0');
			div *= 10.0f;
			s++;
		}
	}

	while (*s == ' ' || *s == '\t')
		s++;
	if (*s != '\0')
		return 0;

	float v = ip + fp / div;
	if (neg)
		v = -v;
	*out = v;
	return 1;
}

static void fmt_deci(char *buf, size_t n, float v)
{
	if (n < 2)
	{
		if (n > 0)
			buf[0] = '\0';
		return;
	}

	int neg = (v < 0.0f);
	if (neg)
		v = -v;
	int32_t s = (int32_t)(v * 10.0f + 0.5f);
	int32_t ip = s / 10;
	int32_t fp = s % 10;
	if (s == 0)
		neg = 0;

	size_t idx = 0;
	if (neg && idx < n - 1)
		buf[idx++] = '-';

	char tmp[12];
	int ti = 0;
	if (ip == 0)
	{
		tmp[ti++] = '0';
	}
	else
	{
		while (ip > 0 && ti < 11)
		{
			tmp[ti++] = (char)('0' + (ip % 10));
			ip /= 10;
		}
	}
	while (ti > 0 && idx < n - 1)
		buf[idx++] = tmp[--ti];

	if (idx < n - 1)
		buf[idx++] = '.';
	if (idx < n - 1)
		buf[idx++] = (char)('0' + (fp % 10));
	buf[idx] = '\0';
}

static void uart_init_full(uint32_t baud)
{
	GPIO_InitTypeDef g = {0};
	USART_InitTypeDef u = {0};

	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_USART1, ENABLE);

	g.GPIO_Pin = GPIO_Pin_9;
	g.GPIO_Speed = GPIO_Speed_50MHz;
	g.GPIO_Mode = GPIO_Mode_AF_PP;
	GPIO_Init(GPIOA, &g);

	g.GPIO_Pin = GPIO_Pin_10;
	g.GPIO_Mode = GPIO_Mode_IN_FLOATING;
	GPIO_Init(GPIOA, &g);

	u.USART_BaudRate = baud;
	u.USART_WordLength = USART_WordLength_8b;
	u.USART_StopBits = USART_StopBits_1;
	u.USART_Parity = USART_Parity_No;
	u.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
	u.USART_Mode = USART_Mode_Tx | USART_Mode_Rx;
	USART_Init(USART1, &u);
	USART_Cmd(USART1, ENABLE);
}

static void log_async(QueueHandle_t q, const char *fmt, ...)
{
	char *msg = (char *)pvPortMalloc(LOG_BUF_SIZE);
	if (msg == NULL)
		return;

	va_list ap;
	va_start(ap, fmt);
	vsnprintf(msg, LOG_BUF_SIZE, fmt, ap);
	va_end(ap);

	if (xQueueSend(q, &msg, 0) != pdTRUE)
	{
		vPortFree(msg);
	}
}

/* -------------------- Tareas -------------------- */

void tarea_impresora(void *pv)
{
	char *msg;
	while (1)
	{
		if (xQueueReceive(q_print, &msg, portMAX_DELAY) == pdTRUE)
		{
			printf("%s", msg);
			vPortFree(msg);
		}
	}
}

void tarea_sensado(void *pv)
{
	TickType_t instante = xTaskGetTickCount();
	float ema = NAN;
	uint8_t ema_init = 0;
	uint8_t reject_count = 0;

	while (1)
	{
		temp_sample_t s;
		s.raw = adc_read_median5(NTC_ADC_CHANNEL); // Mediana de 5: descarta picos del SSR
		float t = ntc_raw_to_celsius(s.raw);

		int plausible = isfinite(t) && (t >= TEMP_MIN_VALID) && (t <= TEMP_MAX_VALID);
		int smooth = ema_init && (fabsf(t - ema) <= MAX_DELTA_PER_SAMPLE);

		if (plausible && (!ema_init || smooth))
		{
			if (!ema_init)
			{
				ema = t;
				ema_init = 1;
			}
			else
			{
				ema = EMA_ALPHA * t + (1.0f - EMA_ALPHA) * ema; // Filtro EMA: tau aprox 50 ms
			}
			reject_count = 0;
			s.celsius = ema;
		}
		else
		{
			if (reject_count < 255)
				reject_count++;
			if (reject_count >= REJECT_THRESHOLD)
			{
				ema_init = 0;
				reject_count = 0;
				s.celsius = NAN;
			}
			else
			{
				s.celsius = ema_init ? ema : NAN;
			}
		}

		xQueueOverwrite(q_temp, &s);
		vTaskDelayUntil(&instante, pdMS_TO_TICKS(PERIODO_SENSADO_MS));
	}
}

void tarea_control(void *pv)
{
	pid_ctx_t pid;
	pid_init(&pid, PID_KP, PID_KI, PID_KD, PID_OUT_MIN, PID_OUT_MAX);

	temp_sample_t s;
	float referencia = SETPOINT_INITIAL;
	TickType_t t_prev = xTaskGetTickCount();
	char sm[14], sr[14];

	float last_sent_meas = NAN;
	float last_sent_ref = NAN;
	uint8_t was_invalid = 0;
	uint16_t nan_count = 0; // Muestras invalidas seguidas

	while (1)
	{
		if (xQueueReceive(q_temp, &s, pdMS_TO_TICKS(CONTROL_TIMEOUT_MS)) != pdTRUE)
		{
			float cero = 0.0f;
			xQueueOverwrite(q_power, &cero);
			pid_reset(&pid);
			continue;
		}

		xQueuePeek(q_setpoint, &referencia, 0);

		if (!isfinite(s.celsius))
		{
			float cero = 0.0f;
			xQueueOverwrite(q_power, &cero);
			pid_reset(&pid);

			if (nan_count < 65535)
				nan_count++;

			if (!was_invalid)
			{
				log_async(q_print, "Sensor invalido (raw=%u)\r\n", (unsigned)s.raw);
				was_invalid = 1;
			}
			if (nan_count >= (NAN_TIMEOUT_MS / PERIODO_SENSADO_MS))
			{ // 5 s sin lecturas validas
				log_async(q_print, "Watchdog: 5 s sin lecturas, duty forzado a 0 %%\r\n");
				nan_count = 0;
			}
			continue;
		}
		was_invalid = 0;
		nan_count = 0;

		if (s.celsius >= MAX_TEMP_SEGURA)
		{
			float cero = 0.0f;
			xQueueOverwrite(q_power, &cero);
			pid_reset(&pid);
			log_async(q_print, "Sobretemperatura: potencia = 0 %%\r\n");
			continue;
		}

		TickType_t t_now = xTaskGetTickCount();
		float dt = (float)(t_now - t_prev) * (float)portTICK_PERIOD_MS / 1000.0f;
		t_prev = t_now;

		float potencia = pid_compute(&pid, referencia, s.celsius, dt);
		xQueueOverwrite(q_power, &potencia);

		int meas_changed = isnan(last_sent_meas) || fabsf(s.celsius - last_sent_meas) >= MEAS_EPS;
		int ref_changed = isnan(last_sent_ref) || fabsf(referencia - last_sent_ref) >= REF_EPS;
		if (meas_changed || ref_changed)
		{
			fmt_deci(sm, sizeof(sm), s.celsius);
			fmt_deci(sr, sizeof(sr), referencia);
			log_async(q_print, "%s,%s\r\n", sm, sr);
			last_sent_meas = s.celsius;
			last_sent_ref = referencia;
		}
	}
}

void tarea_serialsetpoint(void *pv)
{
	char entrada[32];
	size_t indice = 0;

	while (1)
	{
		while (USART_GetFlagStatus(USART1, USART_FLAG_RXNE) != RESET)
		{
			char c = (char)USART_ReceiveData(USART1);

			if (c == '\n' || c == '\r')
			{
				if (indice > 0)
				{
					entrada[indice] = '\0';
					float sp;
					if (parse_float(entrada, &sp) && isfinite(sp) &&
						sp >= SETPOINT_MIN && sp <= SETPOINT_MAX)
					{
						xQueueOverwrite(q_setpoint, &sp);
						char sb[14];
						fmt_deci(sb, sizeof(sb), sp);
						log_async(q_print, "Nuevo setpoint: %s C\r\n", sb);
					}
					else
					{
						log_async(q_print, "Entrada invalida.\r\n");
					}
					indice = 0;
				}
			}
			else if (c != '\b' && c != 127)
			{
				if (indice < sizeof(entrada) - 1)
				{
					entrada[indice++] = c;
				}
				else
				{
					indice = 0;
					log_async(q_print, "Entrada demasiado larga.\r\n");
				}
			}
		}
		vTaskDelay(pdMS_TO_TICKS(RX_POLL_MS));
	}
}

void tarea_actuador(void *pv)
{
	float potencia_ventana = 0.0f;
	TickType_t inicio_ventana = xTaskGetTickCount();
	TickType_t ventana_ticks = pdMS_TO_TICKS(VENTANA_MS);
	TickType_t periodo_ticks = pdMS_TO_TICKS(PERIODO_ACTUACION_MS);

	ssr_write(0);

	while (1)
	{
		TickType_t ahora = xTaskGetTickCount();

		float potencia_solicitada = 0.0f;
		float nueva;
		if (xQueuePeek(q_power, &nueva, 0) == pdTRUE && isfinite(nueva))
		{
			if (nueva < 0.0f)
				nueva = 0.0f;
			if (nueva > 100.0f)
				nueva = 100.0f;
			potencia_solicitada = nueva;
		}

		if ((ahora - inicio_ventana) >= ventana_ticks)
		{
			inicio_ventana += ventana_ticks;
			potencia_ventana = potencia_solicitada;
			if ((ahora - inicio_ventana) >= ventana_ticks)
				inicio_ventana = ahora;
		}

		TickType_t t_on = (TickType_t)(potencia_ventana * (float)ventana_ticks / 100.0f);
		TickType_t t_elapsed = ahora - inicio_ventana;

		ssr_write(potencia_ventana > 0.0f && t_elapsed < t_on); // SSR ON al inicio de la ventana
		vTaskDelay(periodo_ticks);
	}
}

/* -------------------- main -------------------- */

int main(void)
{
#ifdef NVIC_PriorityGroup_2
	NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
#elif defined(NVIC_PriorityGroup_1)
	NVIC_PriorityGroupConfig(NVIC_PriorityGroup_1);
#endif
	SystemCoreClockUpdate();
	Delay_Init();
	uart_init_full(115200);
	Delay_Ms(3000);

	printf("\r\nControl PID temperatura (ganancias validadas)\r\n");
	printf("Kp=%.4f Ki=%.5f Kd=%.4f\r\n", (double)PID_KP, (double)PID_KI, (double)PID_KD);
	printf("SystemClk: %u Hz\r\n", (unsigned)SystemCoreClock);
	printf("FreeRTOS Kernel Version: %s\r\n", tskKERNEL_VERSION_NUMBER);
	printf("Escribe un setpoint (ej. 100) y presiona Enter\r\n");

	ssr_init();
	adc_init();

	q_temp = xQueueCreate(1, sizeof(temp_sample_t));
	q_setpoint = xQueueCreate(1, sizeof(float));
	q_power = xQueueCreate(1, sizeof(float));
	q_print = xQueueCreate(4, sizeof(char *));

	if (!q_temp || !q_setpoint || !q_power || !q_print)
	{
		printf("Error creando colas\r\n");
		ssr_write(0);
		while (1)
			;
	}

	float sp_init = SETPOINT_INITIAL;
	float pow_init = 0.0f;
	xQueueOverwrite(q_setpoint, &sp_init);
	xQueueOverwrite(q_power, &pow_init);

	xTaskCreate(tarea_sensado, "sens", SENSADO_STK, NULL, SENSADO_PRIO, NULL);
	xTaskCreate(tarea_control, "ctrl", CONTROL_STK, NULL, CONTROL_PRIO, NULL);
	xTaskCreate(tarea_serialsetpoint, "serial", SERIAL_STK, NULL, SERIAL_PRIO, NULL);
	xTaskCreate(tarea_actuador, "act", ACTUADOR_STK, NULL, ACTUADOR_PRIO, NULL);
	xTaskCreate(tarea_impresora, "print", PRINT_STK, NULL, PRINT_PRIO, NULL);

	vTaskStartScheduler();

	while (1)
		;
}