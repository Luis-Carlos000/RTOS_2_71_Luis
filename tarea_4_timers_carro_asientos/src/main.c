#include "debug.h"
#include "FreeRTOS.h"
#include "task.h"
#include <stdio.h>
#include <string.h>

#define LED_PORT GPIOB
#define LED_PIN GPIO_Pin_0

/* LED de la placa: activo bajo (pin LOW = ON, pin HIGH = OFF).
   Si en tu placa resulta al revés, intercambia el cuerpo de estos dos macros. */
#define LED_ON() GPIO_ResetBits(LED_PORT, LED_PIN)
#define LED_OFF() GPIO_SetBits(LED_PORT, LED_PIN)

#define BTN_PORT GPIOA
#define BTN_PRES_A1 GPIO_Pin_2
#define BTN_CINT_A1 GPIO_Pin_3
#define BTN_MOV_A1 GPIO_Pin_4
#define BTN_PRES_A2 GPIO_Pin_5
#define BTN_CINT_A2 GPIO_Pin_6
#define BTN_MOV_A2 GPIO_Pin_7
#define BTN_MOTOR GPIO_Pin_8

#define SENSOR_ADC_CHANNEL ADC_Channel_0

#define OLED_ADDR 0x3C
#define SCREEN_WIDTH 128
#define PAGES 4

#define PARPADEOS 5
#define TIMER_PERIODO_MS 250
#define MOV_HOLD_MS 3000 // Tiempo que el sensor de movimiento queda "activo" tras la ultima deteccion

#define CTRL_PRIO 3
#define CTRL_STK 384
#define DISP_PRIO 2
#define DISP_STK 512
#define HB_PRIO 1
#define HB_STK 256

#define FASE_IDLE 0
#define FASE_BLINK 1
#define FASE_FIJO 2

static volatile uint8_t fase_a1;
static volatile uint8_t cont_a1;
static volatile uint8_t fase_a2;
static volatile uint8_t cont_a2;

static volatile uint8_t mov_a1_activo; // Movimiento A1 filtrado (para display)
static volatile uint8_t mov_a2_activo; // Movimiento A2 filtrado (para logica y display)

static volatile uint32_t isr_count = 0;
static volatile uint32_t cnt_ctrl = 0;
static volatile uint32_t cnt_disp = 0;

static uint8_t oledBuf[SCREEN_WIDTH * PAGES];

static const uint8_t font5x7[] = {
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x5F, 0x00, 0x00, 0x00, 0x07, 0x00, 0x07, 0x00,
	0x14, 0x7F, 0x14, 0x7F, 0x14, 0x24, 0x2A, 0x7F, 0x2A, 0x12, 0x23, 0x13, 0x08, 0x64, 0x62,
	0x36, 0x49, 0x55, 0x22, 0x50, 0x00, 0x05, 0x03, 0x00, 0x00, 0x00, 0x1C, 0x22, 0x41, 0x00,
	0x00, 0x41, 0x22, 0x1C, 0x00, 0x14, 0x08, 0x3E, 0x08, 0x14, 0x08, 0x08, 0x3E, 0x08, 0x08,
	0x00, 0x50, 0x30, 0x00, 0x00, 0x08, 0x08, 0x08, 0x08, 0x08, 0x00, 0x60, 0x60, 0x00, 0x00,
	0x20, 0x10, 0x08, 0x04, 0x02, 0x3E, 0x51, 0x49, 0x45, 0x3E, 0x00, 0x42, 0x7F, 0x40, 0x00,
	0x42, 0x61, 0x51, 0x49, 0x46, 0x21, 0x41, 0x45, 0x4B, 0x31, 0x18, 0x14, 0x12, 0x7F, 0x10,
	0x27, 0x45, 0x45, 0x45, 0x39, 0x3C, 0x4A, 0x49, 0x49, 0x30, 0x01, 0x71, 0x09, 0x05, 0x03,
	0x36, 0x49, 0x49, 0x49, 0x36, 0x06, 0x49, 0x49, 0x29, 0x1E, 0x00, 0x36, 0x36, 0x00, 0x00,
	0x00, 0x56, 0x36, 0x00, 0x00, 0x00, 0x08, 0x14, 0x22, 0x41, 0x14, 0x14, 0x14, 0x14, 0x14,
	0x41, 0x22, 0x14, 0x08, 0x00, 0x02, 0x01, 0x51, 0x09, 0x06, 0x32, 0x49, 0x79, 0x41, 0x3E,
	0x7E, 0x11, 0x11, 0x11, 0x7E, 0x7F, 0x49, 0x49, 0x49, 0x36, 0x3E, 0x41, 0x41, 0x41, 0x22,
	0x7F, 0x41, 0x41, 0x22, 0x1C, 0x7F, 0x49, 0x49, 0x49, 0x41, 0x7F, 0x09, 0x09, 0x01, 0x01,
	0x3E, 0x41, 0x41, 0x51, 0x32, 0x7F, 0x08, 0x08, 0x08, 0x7F, 0x00, 0x41, 0x7F, 0x41, 0x00,
	0x20, 0x40, 0x41, 0x3F, 0x01, 0x7F, 0x08, 0x14, 0x22, 0x41, 0x7F, 0x40, 0x40, 0x40, 0x40,
	0x7F, 0x02, 0x04, 0x02, 0x7F, 0x7F, 0x04, 0x08, 0x10, 0x7F, 0x3E, 0x41, 0x41, 0x41, 0x3E,
	0x7F, 0x09, 0x09, 0x09, 0x06, 0x3E, 0x41, 0x51, 0x21, 0x5E, 0x7F, 0x09, 0x19, 0x29, 0x46,
	0x46, 0x49, 0x49, 0x49, 0x31, 0x01, 0x01, 0x7F, 0x01, 0x01, 0x3F, 0x40, 0x40, 0x40, 0x3F,
	0x1F, 0x20, 0x40, 0x20, 0x1F, 0x7F, 0x20, 0x18, 0x20, 0x7F, 0x63, 0x14, 0x08, 0x14, 0x63,
	0x03, 0x04, 0x78, 0x04, 0x03, 0x61, 0x51, 0x49, 0x45, 0x43, 0x00, 0x00, 0x7F, 0x41, 0x41,
	0x02, 0x04, 0x08, 0x10, 0x20, 0x41, 0x41, 0x7F, 0x00, 0x00, 0x04, 0x02, 0x01, 0x02, 0x04,
	0x40, 0x40, 0x40, 0x40, 0x40, 0x00, 0x01, 0x02, 0x04, 0x00, 0x20, 0x54, 0x54, 0x54, 0x78,
	0x7F, 0x48, 0x44, 0x44, 0x38, 0x38, 0x44, 0x44, 0x44, 0x20, 0x38, 0x44, 0x44, 0x48, 0x7F,
	0x38, 0x54, 0x54, 0x54, 0x18, 0x08, 0x7E, 0x09, 0x01, 0x02, 0x08, 0x14, 0x54, 0x54, 0x3C,
	0x7F, 0x08, 0x04, 0x04, 0x78, 0x00, 0x44, 0x7D, 0x40, 0x00, 0x20, 0x40, 0x44, 0x3D, 0x00,
	0x00, 0x7F, 0x10, 0x28, 0x44, 0x00, 0x41, 0x7F, 0x40, 0x00, 0x7C, 0x04, 0x18, 0x04, 0x78,
	0x7C, 0x08, 0x04, 0x04, 0x78, 0x38, 0x44, 0x44, 0x44, 0x38, 0x7C, 0x14, 0x14, 0x14, 0x08,
	0x08, 0x14, 0x14, 0x18, 0x7C, 0x7C, 0x08, 0x04, 0x04, 0x08, 0x48, 0x54, 0x54, 0x54, 0x20,
	0x04, 0x3F, 0x44, 0x40, 0x20, 0x3C, 0x40, 0x40, 0x20, 0x7C, 0x1C, 0x20, 0x40, 0x20, 0x1C,
	0x3C, 0x40, 0x30, 0x40, 0x3C, 0x44, 0x28, 0x10, 0x28, 0x44, 0x0C, 0x50, 0x50, 0x50, 0x3C,
	0x44, 0x64, 0x54, 0x4C, 0x44, 0x00, 0x08, 0x36, 0x41, 0x00, 0x00, 0x00, 0x7F, 0x00, 0x00,
	0x00, 0x41, 0x36, 0x08, 0x00, 0x08, 0x08, 0x2A, 0x1C, 0x08};

void I2C1_Init(void)
{
	GPIO_InitTypeDef g = {0};
	I2C_InitTypeDef i = {0};
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB | RCC_APB2Periph_AFIO, ENABLE);
	RCC_APB1PeriphClockCmd(RCC_APB1Periph_I2C1, ENABLE);
	g.GPIO_Pin = GPIO_Pin_6 | GPIO_Pin_7;
	g.GPIO_Mode = GPIO_Mode_AF_OD;
	g.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOB, &g);
	i.I2C_ClockSpeed = 100000;
	i.I2C_Mode = I2C_Mode_I2C;
	i.I2C_DutyCycle = I2C_DutyCycle_2;
	i.I2C_OwnAddress1 = 0x00;
	i.I2C_Ack = I2C_Ack_Enable;
	i.I2C_AcknowledgedAddress = I2C_AcknowledgedAddress_7bit;
	I2C_Init(I2C1, &i);
	I2C_Cmd(I2C1, ENABLE);
}

void I2C_WriteReg(uint8_t addr, uint8_t reg, uint8_t data)
{
	while (I2C_GetFlagStatus(I2C1, I2C_FLAG_BUSY))
		;
	I2C_GenerateSTART(I2C1, ENABLE);
	while (!I2C_CheckEvent(I2C1, I2C_EVENT_MASTER_MODE_SELECT))
		;
	I2C_Send7bitAddress(I2C1, addr << 1, I2C_Direction_Transmitter);
	while (!I2C_CheckEvent(I2C1, I2C_EVENT_MASTER_TRANSMITTER_MODE_SELECTED))
		;
	I2C_SendData(I2C1, reg);
	while (!I2C_CheckEvent(I2C1, I2C_EVENT_MASTER_BYTE_TRANSMITTED))
		;
	I2C_SendData(I2C1, data);
	while (!I2C_CheckEvent(I2C1, I2C_EVENT_MASTER_BYTE_TRANSMITTED))
		;
	I2C_GenerateSTOP(I2C1, ENABLE);
}

void OLED_WriteCommand(uint8_t cmd) { I2C_WriteReg(OLED_ADDR, 0x00, cmd); }

void OLED_Init(void)
{
	Delay_Ms(100);
	OLED_WriteCommand(0xAE);
	OLED_WriteCommand(0xD5);
	OLED_WriteCommand(0x80);
	OLED_WriteCommand(0xA8);
	OLED_WriteCommand(0x1F);
	OLED_WriteCommand(0xD3);
	OLED_WriteCommand(0x00);
	OLED_WriteCommand(0x40);
	OLED_WriteCommand(0x8D);
	OLED_WriteCommand(0x14);
	OLED_WriteCommand(0x20);
	OLED_WriteCommand(0x00);
	OLED_WriteCommand(0xA1);
	OLED_WriteCommand(0xC8);
	OLED_WriteCommand(0xDA);
	OLED_WriteCommand(0x02);
	OLED_WriteCommand(0x81);
	OLED_WriteCommand(0x8F);
	OLED_WriteCommand(0xD9);
	OLED_WriteCommand(0xF1);
	OLED_WriteCommand(0xDB);
	OLED_WriteCommand(0x40);
	OLED_WriteCommand(0xA4);
	OLED_WriteCommand(0xA6);
	OLED_WriteCommand(0xAF);
}

void OLED_ClearBuf(void) { memset(oledBuf, 0, sizeof(oledBuf)); }

void OLED_DrawChar(uint8_t x, uint8_t page, char c)
{
	if (page >= PAGES)
		return;
	if (x + 6 > SCREEN_WIDTH)
		return;
	if ((uint8_t)c < 32 || (uint8_t)c > 127)
		c = '?';
	const uint8_t *p = &font5x7[((uint8_t)c - 32) * 5];
	for (uint8_t i = 0; i < 5; i++)
		oledBuf[page * SCREEN_WIDTH + x + i] = p[i];
	oledBuf[page * SCREEN_WIDTH + x + 5] = 0x00;
}

void OLED_DrawString(uint8_t x, uint8_t page, const char *s)
{
	while (*s)
	{
		OLED_DrawChar(x, page, *s++);
		x += 6;
		if (x + 6 > SCREEN_WIDTH)
			break;
	}
}

void OLED_Flush(void)
{
	for (uint8_t page = 0; page < PAGES; page++)
	{
		OLED_WriteCommand(0xB0 + page);
		OLED_WriteCommand(0x00);
		OLED_WriteCommand(0x10);
		while (I2C_GetFlagStatus(I2C1, I2C_FLAG_BUSY))
			;
		I2C_GenerateSTART(I2C1, ENABLE);
		while (!I2C_CheckEvent(I2C1, I2C_EVENT_MASTER_MODE_SELECT))
			;
		I2C_Send7bitAddress(I2C1, OLED_ADDR << 1, I2C_Direction_Transmitter);
		while (!I2C_CheckEvent(I2C1, I2C_EVENT_MASTER_TRANSMITTER_MODE_SELECTED))
			;
		I2C_SendData(I2C1, 0x40);
		while (!I2C_CheckEvent(I2C1, I2C_EVENT_MASTER_BYTE_TRANSMITTED))
			;
		for (uint8_t col = 0; col < SCREEN_WIDTH; col++)
		{
			I2C_SendData(I2C1, oledBuf[page * SCREEN_WIDTH + col]);
			while (!I2C_CheckEvent(I2C1, I2C_EVENT_MASTER_BYTE_TRANSMITTED))
				;
		}
		I2C_GenerateSTOP(I2C1, ENABLE);
	}
}

static void gpio_init(void)
{
	GPIO_InitTypeDef g = {0};
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOB, ENABLE);

	g.GPIO_Pin = LED_PIN;
	g.GPIO_Mode = GPIO_Mode_Out_PP;
	g.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(LED_PORT, &g);
	LED_OFF(); // Arrancar con LED apagado (pin HIGH en activo-bajo)

	g.GPIO_Pin = BTN_PRES_A1 | BTN_CINT_A1 | BTN_MOV_A1 |
				 BTN_PRES_A2 | BTN_CINT_A2 | BTN_MOV_A2 | BTN_MOTOR;
	g.GPIO_Mode = GPIO_Mode_IPD;
	GPIO_Init(GPIOA, &g);

	g.GPIO_Pin = GPIO_Pin_0;
	g.GPIO_Mode = GPIO_Mode_AIN;
	GPIO_Init(GPIOA, &g);
}

static void adc_init(void)
{
	ADC_InitTypeDef a = {0};
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_ADC1, ENABLE);
	RCC_ADCCLKConfig(RCC_PCLK2_Div8);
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

static uint16_t adc_read(uint8_t ch)
{
	ADC_RegularChannelConfig(ADC1, ch, 1, ADC_SampleTime_55Cycles5);
	ADC_SoftwareStartConvCmd(ADC1, ENABLE);
	while (!ADC_GetFlagStatus(ADC1, ADC_FLAG_EOC))
		;
	return ADC_GetConversionValue(ADC1);
}

static void tim2_init(void)
{
	TIM_TimeBaseInitTypeDef tb = {0};
	NVIC_InitTypeDef nvic = {0};
	RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2, ENABLE);

	tb.TIM_Prescaler = (SystemCoreClock / 10000) - 1;
	tb.TIM_Period = (TIMER_PERIODO_MS * 10) - 1;
	tb.TIM_CounterMode = TIM_CounterMode_Up;
	tb.TIM_ClockDivision = TIM_CKD_DIV1;
	TIM_TimeBaseInit(TIM2, &tb);

	TIM_ClearITPendingBit(TIM2, TIM_IT_Update);
	TIM_ITConfig(TIM2, TIM_IT_Update, ENABLE);

	nvic.NVIC_IRQChannel = TIM2_IRQn;
	nvic.NVIC_IRQChannelPreemptionPriority = 1;
	nvic.NVIC_IRQChannelSubPriority = 0;
	nvic.NVIC_IRQChannelCmd = ENABLE;
	NVIC_Init(&nvic);

	TIM_Cmd(TIM2, ENABLE);
}

void TIM2_IRQHandler(void) __attribute__((interrupt()));
void TIM2_IRQHandler(void)
{
	if (TIM_GetITStatus(TIM2, TIM_IT_Update) != RESET)
	{
		TIM_ClearITPendingBit(TIM2, TIM_IT_Update);

		isr_count++;

		if (fase_a1 == FASE_BLINK)
		{
			cont_a1++;
			if (cont_a1 >= (PARPADEOS * 2))
				fase_a1 = FASE_FIJO;
		}
		if (fase_a2 == FASE_BLINK)
		{
			cont_a2++;
			if (cont_a2 >= (PARPADEOS * 2))
				fase_a2 = FASE_FIJO;
		}

		if (fase_a1 == FASE_FIJO || fase_a2 == FASE_FIJO)
		{
			LED_ON();
		}
		else if (fase_a1 == FASE_BLINK || fase_a2 == FASE_BLINK)
		{
			if (GPIO_ReadOutputDataBit(LED_PORT, LED_PIN))
				GPIO_ResetBits(LED_PORT, LED_PIN);
			else
				GPIO_SetBits(LED_PORT, LED_PIN);
		}
		else
		{
			LED_OFF();
		}
	}
}

void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName)
{
	(void)xTask;
	taskDISABLE_INTERRUPTS();
	printf("[t=%u] STACK OVERFLOW: %s\r\n", (unsigned)xTaskGetTickCount(), pcTaskName);
	while (1)
		;
}

void vApplicationMallocFailedHook(void)
{
	taskDISABLE_INTERRUPTS();
	printf("[t=%u] MALLOC FAILED\r\n", (unsigned)xTaskGetTickCount());
	while (1)
		;
}

static uint8_t leer_btn(uint16_t pin) { return GPIO_ReadInputDataBit(BTN_PORT, pin) ? 1 : 0; }

void tarea_control(void *pv)
{
	printf("[t=%u] ctrl arrancó\r\n", (unsigned)xTaskGetTickCount());

	uint8_t mov_a1_ever = 0; // Bandera: "alguna vez se detecto movimiento desde el arranque"
	uint8_t mov_a2_ever = 0;
	TickType_t last_mov_a1_tick = 0; // Instante de la ultima deteccion cruda
	TickType_t last_mov_a2_tick = 0;

	while (1)
	{
		uint8_t motor = leer_btn(BTN_MOTOR);
		uint8_t pres_a1 = leer_btn(BTN_PRES_A1);
		uint8_t cint_a1 = leer_btn(BTN_CINT_A1);
		uint8_t mov_a1 = leer_btn(BTN_MOV_A1);
		uint8_t pres_a2 = leer_btn(BTN_PRES_A2);
		uint8_t cint_a2 = leer_btn(BTN_CINT_A2);
		uint8_t mov_a2 = leer_btn(BTN_MOV_A2);

		TickType_t ahora = xTaskGetTickCount(); // Timestamp para el filtro de movimiento

		if (mov_a1)
		{
			last_mov_a1_tick = ahora;
			mov_a1_ever = 1;
		}
		if (mov_a2)
		{
			last_mov_a2_tick = ahora;
			mov_a2_ever = 1;
		}

		/* Queda activo mientras (ahora - ultima_deteccion) < MOV_HOLD_MS */
		uint8_t m1 = mov_a1_ever && ((ahora - last_mov_a1_tick) < pdMS_TO_TICKS(MOV_HOLD_MS));
		uint8_t m2 = mov_a2_ever && ((ahora - last_mov_a2_tick) < pdMS_TO_TICKS(MOV_HOLD_MS));

		uint8_t debe_a1 = motor && pres_a1 && !cint_a1;
		uint8_t debe_a2 = motor && pres_a2 && !cint_a2 && m2;

		taskENTER_CRITICAL();

		mov_a1_activo = m1;
		mov_a2_activo = m2;

		if (!debe_a1)
		{
			if (fase_a1 != FASE_IDLE)
			{
				fase_a1 = FASE_IDLE;
				cont_a1 = 0;
			}
		}
		else if (fase_a1 == FASE_IDLE)
		{
			fase_a1 = FASE_BLINK;
			cont_a1 = 0;
		}

		if (!debe_a2)
		{
			if (fase_a2 != FASE_IDLE)
			{
				fase_a2 = FASE_IDLE;
				cont_a2 = 0;
			}
		}
		else if (fase_a2 == FASE_IDLE)
		{
			fase_a2 = FASE_BLINK;
			cont_a2 = 0;
		}

		taskEXIT_CRITICAL();

		cnt_ctrl++;

		if ((cnt_ctrl % 40) == 0)
		{
			printf("[t=%u] ctrl m=%u pa1=%u ca1=%u ma1=%u(%u) pa2=%u ca2=%u ma2=%u(%u) | f1=%u f2=%u | isr=%u\r\n",
				   (unsigned)ahora,
				   motor, pres_a1, cint_a1, mov_a1, m1,
				   pres_a2, cint_a2, mov_a2, m2,
				   fase_a1, fase_a2,
				   (unsigned)isr_count);
		}

		vTaskDelay(pdMS_TO_TICKS(50));
	}
}

static const char *estado_str(uint8_t fase, uint8_t pres, uint8_t cint, uint8_t mov)
{
	if (fase == FASE_FIJO)
		return "ALARM";
	if (fase == FASE_BLINK)
		return "BLINK";
	if (!pres)
		return "OFF";
	if (!mov)
		return "LOAD";
	if (cint)
		return "OK";
	return "?";
}

void tarea_display(void *pv)
{
	char linea[22];
	printf("[t=%u] disp arrancó\r\n", (unsigned)xTaskGetTickCount());

	while (1)
	{
		uint8_t motor = leer_btn(BTN_MOTOR);
		uint8_t pres_a1 = leer_btn(BTN_PRES_A1);
		uint8_t cint_a1 = leer_btn(BTN_CINT_A1);
		uint8_t pres_a2 = leer_btn(BTN_PRES_A2);
		uint8_t cint_a2 = leer_btn(BTN_CINT_A2);

		uint16_t raw = adc_read(SENSOR_ADC_CHANNEL);

		taskENTER_CRITICAL();
		uint8_t f1 = fase_a1, f2 = fase_a2;
		uint8_t m1 = mov_a1_activo, m2 = mov_a2_activo; // Estados filtrados (no crudos) para mostrar
		taskEXIT_CRITICAL();

		cnt_disp++;

		if ((cnt_disp % 10) == 0)
		{
			printf("[t=%u] disp raw=%u f1=%u f2=%u | m1=%u m2=%u\r\n",
				   (unsigned)xTaskGetTickCount(),
				   (unsigned)raw, f1, f2, m1, m2);
		}

		OLED_ClearBuf();

		/* Columna izquierda: estado del lazo */
		snprintf(linea, sizeof(linea), "A1:%s", estado_str(f1, pres_a1, cint_a1, 1));
		OLED_DrawString(0, 0, linea);
		snprintf(linea, sizeof(linea), "A2:%s", estado_str(f2, pres_a2, cint_a2, m2));
		OLED_DrawString(0, 1, linea);
		snprintf(linea, sizeof(linea), "MOT:%s", motor ? "ON" : "OFF");
		OLED_DrawString(0, 2, linea);
		snprintf(linea, sizeof(linea), "SEN:%u", (unsigned)raw);
		OLED_DrawString(0, 3, linea);

		/* Columna derecha: estado efectivo de los sensores (movimiento ya filtrado) */
		snprintf(linea, sizeof(linea), "P:%cC:%cM:%c",
				 pres_a1 ? '1' : '0', cint_a1 ? '1' : '0', m1 ? '1' : '0');
		OLED_DrawString(66, 0, linea);

		snprintf(linea, sizeof(linea), "P:%cC:%cM:%c",
				 pres_a2 ? '1' : '0', cint_a2 ? '1' : '0', m2 ? '1' : '0');
		OLED_DrawString(66, 1, linea);

		snprintf(linea, sizeof(linea), "M:%c", motor ? '1' : '0');
		OLED_DrawString(66, 2, linea);

		OLED_Flush();

		vTaskDelay(pdMS_TO_TICKS(200));
	}
}

void tarea_heartbeat(void *pv)
{
	printf("[t=%u] heartbeat arrancó\r\n", (unsigned)xTaskGetTickCount());
	while (1)
	{
		printf("[HB t=%u] isr=%u ctrl=%u disp=%u heap=%u\r\n",
			   (unsigned)xTaskGetTickCount(),
			   (unsigned)isr_count, (unsigned)cnt_ctrl, (unsigned)cnt_disp,
			   (unsigned)xPortGetFreeHeapSize());
		vTaskDelay(pdMS_TO_TICKS(1000));
	}
}

int main(void)
{
#ifdef NVIC_PriorityGroup_2
	NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
#elif defined(NVIC_PriorityGroup_1)
	NVIC_PriorityGroupConfig(NVIC_PriorityGroup_1);
#endif
	SystemCoreClockUpdate();
	Delay_Init();
	USART_Printf_Init(115200);
	Delay_Ms(3000);

	printf("\r\n=== Sistema cinturones + botones OLED (LED activo bajo, hold 3s) ===\r\n");
	printf("SystemClk: %u Hz\r\n", (unsigned)SystemCoreClock);

	gpio_init();
	adc_init();
	I2C1_Init();

	void *tmp = pvPortMalloc(4);
	if (tmp)
		vPortFree(tmp);
	printf("Heap tras init: %u bytes\r\n", (unsigned)xPortGetFreeHeapSize());

	OLED_Init();
	OLED_ClearBuf();
	OLED_DrawString(0, 1, "Iniciando...");
	OLED_Flush();
	printf("OLED OK\r\n");

	tim2_init();
	printf("TIM2 OK\r\n");

	BaseType_t r1 = xTaskCreate(tarea_control, "ctrl", CTRL_STK, NULL, CTRL_PRIO, NULL);
	BaseType_t r2 = xTaskCreate(tarea_display, "disp", DISP_STK, NULL, DISP_PRIO, NULL);
	BaseType_t r3 = xTaskCreate(tarea_heartbeat, "hb", HB_STK, NULL, HB_PRIO, NULL);
	printf("Tareas: ctrl=%s disp=%s hb=%s\r\n",
		   r1 == pdPASS ? "OK" : "FAIL",
		   r2 == pdPASS ? "OK" : "FAIL",
		   r3 == pdPASS ? "OK" : "FAIL");
	printf("Heap tras tareas: %u bytes\r\n", (unsigned)xPortGetFreeHeapSize());
	printf("Arrancando scheduler...\r\n");

	vTaskStartScheduler();

	printf("Scheduler retorno, algo salio mal\r\n");
	while (1)
		;
}