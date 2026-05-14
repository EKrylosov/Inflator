/*
*********************************************************************************************************
*
*                   (c) Copyright 2003-2026, INITEC, Ekaterinburg. Russia.
*                                    All Rights Reserved
*
*
* Project     : ControllerESP
*
* Filemane    : ControllerESP.ino
*
* Target      : ESP32
* For         : Arduino
*
* Description : Контроллер накачки шин
*
*
*********************************************************************************************************
*/

/*
*********************************************************************************************************
*
*                                         REVISION HISTORY
*
*
* Created     : Крылосов Е.Н.
* By          : 20.04.2026
*
*********************************************************************************************************
*/

/*
*********************************************************************************************************
*                                              INCLUDES
*********************************************************************************************************
*/

#include "Include.h"
#include "Par.h"
#include "Disp.h"
#include "Menu.h"
#include "Show.h"
#include "Keyb.h"
#include "Edit.h"
#include "Modbus.h"
#include "Prc.h"

/*
*********************************************************************************************************
*                                           LOCAL VARIABLES
*********************************************************************************************************
*/

static uint32_t _last_log_time = 0;

/*
*********************************************************************************************************
*                                      LOCAL FUNCTION PROTOTYPES
*********************************************************************************************************
*/

static void     Main_KeybRefresh(void);
static void     LogInflatorState(void);

/*
*********************************************************************************************************
*                                           GLOBAL FUNCTIONS
*********************************************************************************************************
*/

// setup - инициализация системы.
void setup(void) {
	Serial.begin(115200);

	ParInit();
	ModbusInit();

	KeybInit();
	KeybSetAllLEDsColor(KEYB_LED_BLUE);
	KeybSetAllLEDsEnabled(true);

	DispInit();

	PrcInit();

	MenuSetMode(WELCOME);

	_last_log_time = millis();
}

// loop - основной цикл.
void loop(void) {
	ModbusMain();
	MenuMain();
	PrcMain();

	Main_KeybRefresh();

	// Логирование состояния Inflator раз в секунду.
	uint32_t now = millis();
	if (now - _last_log_time >= 1000) {
		_last_log_time = now;
		LogInflatorState();
	}
}

/*
*********************************************************************************************************
*                                            LOCAL FUNCTIONS
*********************************************************************************************************
*/

// Обработка клавиатуры.
static void Main_KeybRefresh(void) {
	uint8_t event;

	KeybMain();
	event = KeybGetEvent();

	if (event != KEYB_EVENT_NONE) {
		Serial.println(event);

		if ((event >= KEYB_EVENT_LF) && (event <= KEYB_EVENT_ESC)) {
			if (EditIsEdit()) {
				switch (event) {
				case KEYB_EVENT_LF:
					EditDecDigit();
					break;
				case KEYB_EVENT_RT:
					EditIncDigit();
					break;
				case KEYB_EVENT_OK:
					if (EditGetPos() == 1) {
						EditResetEdit();
						MenuKeyFunction[MenuGetMode()][event - 1]();
					} else {
						EditMoveNext();
					}
					break;
				case KEYB_EVENT_ESC:
					EditResetEdit();
					MenuKeyFunction[MenuGetMode()][event - 1]();
					break;
				}
			} else {
				MenuKeyFunction[MenuGetMode()][event - 1]();
			}
		}
	}

	// Перерисовка при необходимости.
	if (ShowIsRefresh()) {
		DispFillScreen(DISP_COLOR_BLACK);
		ShowMode[MenuGetMode()]();
		ShowResetRefresh();
	}

	if (EditIsEdit()) {
		DispPutNumEdit(EditGetNumPosX(), EditGetNumPosY(),
		               EditGetNum(), EditGetLen(), TRUE,
		               EditGetDigitsPostDot(), DISP_COLOR_YELLOW,
		               DISP_COLOR_BLACK, EditGetPos() - 1, FALSE);
	}
}

// Логирование состояния Inflator.
static void LogInflatorState(void) {
	Inflator &inflator = PrcGetInflator();
	GaugeP   &gauge    = PrcGetGaugeP();

	InflatorState state   = inflator.getState();
	uint32_t      target  = inflator.getTargetPressure();
	uint32_t      pressure = gauge.getPressure();
	uint32_t      start   = inflator.getPressureAtStart();
	uint8_t       progress = inflator.getProgressPercent();
	uint8_t       valve_state = inflator.getValveState();
	uint32_t      t_infl  = inflator.getLastInflationTimeMs();
	uint32_t      t_bleed = inflator.getLastBleedTimeMs();

	// Состояние в виде строки.
	const char *state_str;
	switch (state) {
	case INFLATOR_WAIT_CONNECT:     state_str = "WAIT"; break;
	case INFLATOR_WAIT_DISCONNECT:  state_str = "DISCONN"; break;
	case INFLATOR_FIRST_INFLATION:  state_str = "FIRST"; break;
	case INFLATOR_STABILIZATION:    state_str = "STAB"; break;
	case INFLATOR_MEASURE:          state_str = "MEAS"; break;
	case INFLATOR_INFLATION:        state_str = "INFL"; break;
	case INFLATOR_BLEED:            state_str = "BLEED"; break;
	case INFLATOR_ERROR:            state_str = "ERROR"; break;
	default:                        state_str = "????"; break;
	}

	// Клапаны в виде строки.
	char valves[8];
	valves[0] = (valve_state & 0x04) ? 'I' : '.';
	valves[1] = (valve_state & 0x02) ? 'N' : '.';
	valves[2] = (valve_state & 0x01) ? 'B' : '.';
	valves[3] = '\0';

	// Форматированный вывод.
	Serial.print("[");
	Serial.print(millis());
	Serial.print("] ");

	Serial.print("P=");
	Serial.print(pressure / 100);
	Serial.print(".");
	if (pressure % 100 < 10) Serial.print("0");
	Serial.print(pressure % 100);
	Serial.print(" ");

	Serial.print("T=");
	Serial.print(target / 100);
	Serial.print(".");
	if (target % 100 < 10) Serial.print("0");
	Serial.print(target % 100);
	Serial.print(" ");

	Serial.print("S=");
	Serial.print(start / 100);
	Serial.print(".");
	if (start % 100 < 10) Serial.print("0");
	Serial.print(start % 100);
	Serial.print(" ");

	Serial.print("PRG=");
	Serial.print(progress);
	Serial.print("% ");

	Serial.print("STATE=");
	Serial.print(state_str);
	Serial.print(" ");

	Serial.print("VALVES=");
	Serial.print(valves);
	Serial.print(" ");

	Serial.print("Tinf=");
	if (t_infl > 0) Serial.print(t_infl);
	else Serial.print("-");
	Serial.print(" ");

	Serial.print("Tbld=");
	if (t_bleed > 0) Serial.print(t_bleed);
	else Serial.print("-");

	Serial.println();
}