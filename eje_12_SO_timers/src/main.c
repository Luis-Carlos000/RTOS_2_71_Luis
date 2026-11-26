#include "debug.h"
#include "FreeRTOS.h"
#include "task.h"
#include "timers.h"

#define LED_PORT GPIOA
#define LED_PIN GPIO_Pin_0
#define TIMER_PERIODO_MS 500

static TimerHandle_t led_timer;

static void led_gpio_init(void)
{
	GPIO_InitTypeDef g = {0};
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);
	g.GPIO_Pin = LED_PIN;
	g.GPIO_Mode = GPIO_Mode_Out_PP;
	g.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(LED_PORT, &g);
}

static void led_timer_callback(TimerHandle_t xTimer)
{
	static uint8_t state = 0;
	state = !state; // Alterna el estado en cada disparo del timer
	if (state)
		GPIO_SetBits(LED_PORT, LED_PIN);
	else
		GPIO_ResetBits(LED_PORT, LED_PIN);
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

	printf("\r\nBlink por software timer\r\n");
	printf("SystemClk: %u Hz\r\n", (unsigned)SystemCoreClock);
	printf("FreeRTOS Kernel Version: %s\r\n", tskKERNEL_VERSION_NUMBER);

	led_gpio_init();

	led_timer = xTimerCreate("led", pdMS_TO_TICKS(TIMER_PERIODO_MS), pdTRUE, NULL, led_timer_callback);
	if (led_timer == NULL)
	{
		printf("Error creando el timer\r\n");
		while (1)
			;
	}
	xTimerStart(led_timer, 0);

	vTaskStartScheduler();

	while (1)
		;
}