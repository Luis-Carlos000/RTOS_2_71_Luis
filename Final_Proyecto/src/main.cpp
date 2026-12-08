#include <Arduino.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <Adafruit_NeoPixel.h>
#include <Preferences.h>
#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

// ==================== PINES ====================
#define PIN_SW 5
#define PIN_A 17
#define PIN_B 16
#define PIN_SDA 21
#define PIN_SCL 22
#define PIN_LED 19

// ==================== CONFIG ====================
#define NUM_LEDS 60
#define DEBOUNCE_MS 50
#define TICK_MS_BASE 35
#define TICK_MS_MIN 12
#define WALL_POS_INIT (NUM_LEDS - 1)
#define WALL_POS_MIN 15
#define HIT_ZONE_WIDTH 4
#define POINTS_PER_LEVEL 2
#define SPEED_STEP 2
#define WALL_STEP 3

// ==================== MODOS Y ESTADOS ====================
enum GameMode
{
	MODE_SPEED = 0,
	MODE_WALL = 1,
	MODE_COMBINED = 2
};
enum GameState
{
	MENU,
	PLAYING,
	GAME_OVER
};

const char *modeShort[] = {"VEL", "PAR", "COM"};
const char *modeLong[] = {"Velocidad", "Pared", "Combinado"};

// ==================== OBJETOS ====================
LiquidCrystal_I2C lcd(0x27, 16, 2);
Adafruit_NeoPixel strip(NUM_LEDS, PIN_LED, NEO_GRB + NEO_KHZ800);
Preferences prefs;

// ==================== ENCODER ====================
portMUX_TYPE encoderMux = portMUX_INITIALIZER_UNLOCKED;
volatile int32_t encoderPos = 0;
volatile int8_t encoderAccumulator = 0;
volatile uint8_t encoderLastState = 0;

const int8_t encoderTable[16] = {
	0, -1, 1, 0,
	1, 0, 0, -1,
	-1, 0, 0, 1,
	0, 1, -1, 0};

void IRAM_ATTR encoderISR()
{
	uint8_t A = gpio_get_level((gpio_num_t)PIN_A);
	uint8_t B = gpio_get_level((gpio_num_t)PIN_B);
	uint8_t s = (A << 1) | B;
	portENTER_CRITICAL_ISR(&encoderMux);
	encoderAccumulator += encoderTable[(encoderLastState << 2) | s];
	encoderLastState = s;
	if (encoderAccumulator >= 4)
	{
		encoderPos++;
		encoderAccumulator = 0;
	}
	else if (encoderAccumulator <= -4)
	{
		encoderPos--;
		encoderAccumulator = 0;
	}
	portEXIT_CRITICAL_ISR(&encoderMux);
}

int32_t getEncoderPosition()
{
	int32_t p;
	portENTER_CRITICAL(&encoderMux);
	p = encoderPos;
	portEXIT_CRITICAL(&encoderMux);
	return p;
}

// ==================== BOTON ====================
volatile bool buttonPressed = false;
volatile uint32_t buttonLastMs = 0;

void IRAM_ATTR buttonISR()
{
	uint32_t now = (uint32_t)millis();
	if (now - buttonLastMs > DEBOUNCE_MS)
	{
		buttonLastMs = now;
		buttonPressed = true;
	}
}

bool consumeButton()
{
	if (buttonPressed)
	{
		buttonPressed = false;
		return true;
	}
	return false;
}

// ==================== RECORDS ====================
int bestScores[3] = {0, 0, 0};

void loadRecords()
{
	prefs.begin("pong", true);
	bestScores[0] = prefs.getInt("v", 0);
	bestScores[1] = prefs.getInt("p", 0);
	bestScores[2] = prefs.getInt("c", 0);
	prefs.end();
}

void saveRecords()
{
	prefs.begin("pong", false);
	prefs.putInt("v", bestScores[0]);
	prefs.putInt("p", bestScores[1]);
	prefs.putInt("c", bestScores[2]);
	prefs.end();
}

// ==================== ESTADO DEL JUEGO ====================
volatile GameState currentState = MENU;
volatile GameMode currentMode = MODE_SPEED;

volatile int ballPos = 5;
volatile int ballDir = -1; // +1 = hacia pared, -1 = hacia jugador
volatile int score = 0;
volatile int difficulty = 1;
volatile int wallPos = WALL_POS_INIT;
volatile int speedDelay = TICK_MS_BASE;

void computeDifficulty()
{
	int level = score / POINTS_PER_LEVEL;
	difficulty = level + 1;

	if (currentMode == MODE_SPEED || currentMode == MODE_COMBINED)
	{
		speedDelay = TICK_MS_BASE - level * SPEED_STEP;
		if (speedDelay < TICK_MS_MIN)
			speedDelay = TICK_MS_MIN;
	}
	else
	{
		speedDelay = TICK_MS_BASE;
	}

	if (currentMode == MODE_WALL || currentMode == MODE_COMBINED)
	{
		wallPos = WALL_POS_INIT - level * WALL_STEP;
		if (wallPos < WALL_POS_MIN)
			wallPos = WALL_POS_MIN;
	}
	else
	{
		wallPos = WALL_POS_INIT;
	}
}

void startGame(GameMode mode)
{
	currentMode = mode;
	score = 0;
	computeDifficulty();
	ballPos = wallPos; // sale desde la pared
	ballDir = -1;	   // viene hacia el jugador
	currentState = PLAYING;
}

// ==================== RENDER ====================
void renderGame()
{
	strip.clear();

	// Pista (azul tenue)
	for (int i = 0; i <= wallPos && i < NUM_LEDS; i++)
		strip.setPixelColor(i, strip.Color(0, 0, 40));

	// Pared (cyan)
	if (wallPos < NUM_LEDS)
		strip.setPixelColor(wallPos, strip.Color(0, 120, 120));

	// Zona de golpeo (verde) — se ilumina cuando la bola se acerca
	bool danger = (ballDir == -1 && ballPos < HIT_ZONE_WIDTH + 2);
	for (int i = 0; i < HIT_ZONE_WIDTH && i <= wallPos; i++)
		strip.setPixelColor(i, danger ? strip.Color(0, 220, 0)
									  : strip.Color(0, 60, 0));

	// Bola (blanco)
	if (ballPos >= 0 && ballPos < NUM_LEDS)
		strip.setPixelColor(ballPos, strip.Color(255, 255, 255));

	strip.show();
}

void renderGameOver()
{
	for (int i = 0; i < NUM_LEDS; i++)
		strip.setPixelColor(i, strip.Color(120, 0, 0));
	strip.show();
}

// ==================== TAREA DEL JUEGO (CORE 1) ====================
void gameTask(void *pvParameters)
{
	while (true)
	{
		if (currentState != PLAYING)
		{
			vTaskDelay(pdMS_TO_TICKS(50));
			continue;
		}

		TickType_t lastWake = xTaskGetTickCount();

		while (currentState == PLAYING)
		{
			// ¿Golpe del jugador?
			if (consumeButton() && ballDir == -1 &&
				ballPos >= 0 && ballPos < HIT_ZONE_WIDTH)
			{
				ballDir = 1;
				score++;
				computeDifficulty();
			}

			// Avance
			int next = ballPos + ballDir;

			if (next >= wallPos)
			{
				next = wallPos;
				ballDir = -1;
			}
			else if (next < 0)
			{
				currentState = GAME_OVER;
				renderGameOver();
				break;
			}

			ballPos = next;
			renderGame();
			vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(speedDelay));
		}
	}
}

// ==================== TAREA UI (CORE 0) ====================
void uiTask(void *pvParameters)
{
	const int N_ITEMS = 5;
	const char *items[] = {"Velocidad", "Pared", "Combinado", "Records", "Borrar Rec."};

	int menuOption = 0;
	int lastEncPos = 0;
	GameState lastState = MENU;

	// Helper: refresca las 2 líneas del menú
	auto refreshMenu = [&]()
	{
		lcd.setCursor(0, 0);
		lcd.print("Menu:           ");
		char buf[17];
		snprintf(buf, sizeof(buf), ">%-15s", items[menuOption]);
		lcd.setCursor(0, 1);
		lcd.print(buf);
	};

	lcd.init();
	lcd.backlight();
	lcd.clear();
	lcd.setCursor(0, 0);
	lcd.print("Pong LED ESP32");
	vTaskDelay(pdMS_TO_TICKS(1000));

	refreshMenu();
	lastEncPos = getEncoderPosition();

	while (true)
	{
		GameState state = currentState;

		// ----- Transiciones de estado -----
		if (state != lastState)
		{
			if (state == MENU)
			{
				buttonPressed = false;
				while (digitalRead(PIN_SW) == LOW)
				{
					vTaskDelay(pdMS_TO_TICKS(10));
					buttonPressed = false;
				}
				refreshMenu();
				lastEncPos = getEncoderPosition();
			}
			else if (state == PLAYING)
			{
				lcd.clear();
			}
			else if (state == GAME_OVER)
			{
				bool newRecord = (score > bestScores[currentMode]);
				if (newRecord)
				{
					bestScores[currentMode] = score;
					saveRecords();
				}
				lcd.clear();
				lcd.setCursor(0, 0);
				lcd.print(newRecord ? "NEW RECORD!" : "Game Over!");
				lcd.setCursor(0, 1);
				lcd.print("Pts:");
				lcd.print(score);
				lcd.print(" ");
				lcd.print(modeShort[currentMode]);
				vTaskDelay(pdMS_TO_TICKS(2500));
				buttonPressed = false;
				currentState = MENU;
				continue;
			}
			lastState = state;
		}

		// ----- Contenido según estado -----
		if (state == MENU)
		{
			int cur = getEncoderPosition();
			if (cur != lastEncPos)
			{
				menuOption = (menuOption + (cur - lastEncPos)) % N_ITEMS;
				if (menuOption < 0)
					menuOption += N_ITEMS;
				lastEncPos = cur;
				refreshMenu();
			}

			if (consumeButton())
			{
				while (digitalRead(PIN_SW) == LOW)
					vTaskDelay(pdMS_TO_TICKS(10));
				buttonPressed = false;

				if (menuOption == 0)
					startGame(MODE_SPEED);
				else if (menuOption == 1)
					startGame(MODE_WALL);
				else if (menuOption == 2)
					startGame(MODE_COMBINED);
				else if (menuOption == 3)
				{ // Ver records
					lcd.clear();
					lcd.setCursor(0, 0);
					lcd.print("Records");
					lcd.setCursor(0, 1);
					char buf[17];
					snprintf(buf, sizeof(buf), "V:%d P:%d C:%d",
							 bestScores[0], bestScores[1], bestScores[2]);
					lcd.print(buf);
					vTaskDelay(pdMS_TO_TICKS(3500));
					refreshMenu();
				}
				else
				{ // Borrar records
					bestScores[0] = bestScores[1] = bestScores[2] = 0;
					saveRecords();
					lcd.clear();
					lcd.setCursor(0, 0);
					lcd.print("Records");
					lcd.setCursor(0, 1);
					lcd.print("borrados!");
					vTaskDelay(pdMS_TO_TICKS(1500));
					refreshMenu();
				}
			}
		}
		else if (state == PLAYING)
		{
			char l0[17], l1[17];
			snprintf(l0, sizeof(l0), "Pts:%-3d Dif:%-2d", score, difficulty);
			snprintf(l1, sizeof(l1), "%-16s", modeLong[currentMode]);
			lcd.setCursor(0, 0);
			lcd.print(l0);
			lcd.setCursor(0, 1);
			lcd.print(l1);
		}

		vTaskDelay(pdMS_TO_TICKS(80));
	}
}

// ==================== SETUP ====================
void setup()
{
	Serial.begin(115200);

	pinMode(PIN_SW, INPUT_PULLUP);
	pinMode(PIN_A, INPUT_PULLUP);
	pinMode(PIN_B, INPUT_PULLUP);

	encoderLastState = (gpio_get_level((gpio_num_t)PIN_A) << 1) | gpio_get_level((gpio_num_t)PIN_B);

	attachInterrupt(digitalPinToInterrupt(PIN_A), encoderISR, CHANGE);
	attachInterrupt(digitalPinToInterrupt(PIN_B), encoderISR, CHANGE);
	attachInterrupt(digitalPinToInterrupt(PIN_SW), buttonISR, FALLING);

	Wire.begin(PIN_SDA, PIN_SCL);

	strip.begin();
	strip.setBrightness(70);
	strip.clear();
	strip.show();

	loadRecords();

	xTaskCreatePinnedToCore(gameTask, "Game", 4096, NULL, 3, NULL, 1);
	xTaskCreatePinnedToCore(uiTask, "UI", 4096, NULL, 1, NULL, 0);
}

void loop()
{
	vTaskDelay(pdMS_TO_TICKS(1000));
}