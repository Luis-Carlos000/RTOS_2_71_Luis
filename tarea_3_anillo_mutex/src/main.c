#include "debug.h"
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "semphr.h"
#include <stdio.h>

#define TAREA_1_PRIO 2
#define TAREA_1_STK 256
#define TAREA_2_PRIO 2
#define TAREA_2_STK 256
#define TAREA_3_PRIO 2
#define TAREA_3_STK 256
#define TAREA_4_PRIO 2
#define TAREA_4_STK 256
#define TAREA_5_PRIO 2
#define TAREA_5_STK 256

static SemaphoreHandle_t Semaforo_mutex;

int contador = 0;

void TAREA_1(void *pvParameters)
{
	while (1)
	{
		xSemaphoreTake(Semaforo_mutex, portMAX_DELAY);
		printf("T1: %d\r\n", contador);
		contador++;
		xSemaphoreGive(Semaforo_mutex);
		printf("+\r\n");
		vTaskDelay(pdMS_TO_TICKS(200));
	}
}

void TAREA_2(void *pvParameters)
{
	while (1)
	{
		xSemaphoreTake(Semaforo_mutex, portMAX_DELAY);
		printf("T2: %d\r\n", contador);
		contador++;
		xSemaphoreGive(Semaforo_mutex);
		printf("-\r\n");
		vTaskDelay(pdMS_TO_TICKS(200));
	}
}

void TAREA_3(void *pvParameters)
{
	while (1)
	{
		xSemaphoreTake(Semaforo_mutex, portMAX_DELAY);
		printf("T3: %d\r\n", contador);
		contador++;
		xSemaphoreGive(Semaforo_mutex);
		printf("=\r\n");
		vTaskDelay(pdMS_TO_TICKS(200));
	}
}

void TAREA_4(void *pvParameters)
{
	while (1)
	{
		xSemaphoreTake(Semaforo_mutex, portMAX_DELAY);
		printf("T4: %d\r\n", contador);
		contador++;
		xSemaphoreGive(Semaforo_mutex);
		printf("*\r\n");
		vTaskDelay(pdMS_TO_TICKS(200));
	}
}

void TAREA_5(void *pvParameters)
{
	while (1)
	{
		xSemaphoreTake(Semaforo_mutex, portMAX_DELAY);
		printf("T5: %d\r\n", contador);
		contador++;
		xSemaphoreGive(Semaforo_mutex);
		printf(">\r\n");
		vTaskDelay(pdMS_TO_TICKS(200));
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

	printf("SystemClk: %u Hz\r\n", (unsigned)SystemCoreClock);
	printf("FreeRTOS Kernel Version: %s\r\n", tskKERNEL_VERSION_NUMBER);

	Semaforo_mutex = xSemaphoreCreateMutex();

	if (Semaforo_mutex == NULL)
	{
		printf("Error creando objetos RTOS\r\n");
		while (1)
			;
	}

	xTaskCreate(TAREA_1, "Tarea1", TAREA_1_STK, NULL, TAREA_1_PRIO, NULL);
	xTaskCreate(TAREA_2, "Tarea2", TAREA_2_STK, NULL, TAREA_2_PRIO, NULL);
	xTaskCreate(TAREA_3, "Tarea3", TAREA_3_STK, NULL, TAREA_3_PRIO, NULL);
	xTaskCreate(TAREA_4, "Tarea4", TAREA_4_STK, NULL, TAREA_4_PRIO, NULL);
	xTaskCreate(TAREA_5, "Tarea5", TAREA_5_STK, NULL, TAREA_5_PRIO, NULL);

	vTaskStartScheduler();

	while (1)
		;
}