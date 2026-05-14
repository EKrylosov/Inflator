/*
*********************************************************************************************************
*
*                   (c) Copyright 2003-2026, INITEC, Ekaterinburg. Russia.
*                                    All Rights Reserved
*
*
* Project     : ControllerESP
*
* Filemane    : Prc.cpp
*
* Target      : ESP32
* For         : Arduino
*
* Description : Реализация модуля технологического процесса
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

#include "DFRobotDFPlayerMini.h"

#include "Prc.h"
#include "GaugeP.h"
#include "Inflator.h"
#include "Par.h"
#include "Modbus.h"
#include "Menu.h"
#include "Keyb.h"
#include "Show.h"

/*
*********************************************************************************************************
*                                              CONSTANTS
*********************************************************************************************************
*/

/*
*********************************************************************************************************
*                                               MACROS
*********************************************************************************************************
*/

/*
*********************************************************************************************************
*                                           LOCAL DATA TYPES
*********************************************************************************************************
*/

/*
*********************************************************************************************************
*                                           LOCAL CLASSES
*********************************************************************************************************
*/

/*
*********************************************************************************************************
*                                           LOCAL VARIABLES
*********************************************************************************************************
*/

static GaugeP              _prc_gauge_p;
static Inflator            _prc_inflator;
static InflatorState       _prc_last_state;

static HardwareSerial      _prc_df_serial(2);
static DFRobotDFPlayerMini _prc_df_player;

static uint32_t            _prc_previous_millis;
static uint32_t            _prc_time_play_disconnect_wheel_ms_count;

/*
*********************************************************************************************************
*                                           GLOBAL VARIABLES
*********************************************************************************************************
*/

/*
*********************************************************************************************************
*                                             LOCAL TABLES
*********************************************************************************************************
*/

/*
*********************************************************************************************************
*                                      LOCAL FUNCTION PROTOTYPES
*********************************************************************************************************
*/

static void     Prc_RefreshGaugeP          (void);
static void     Prc_UpdateInflatorParams   (void);
static void     Prc_ControlValves          (void);
static void     PrcPlayProcessBegin        (void);
static void     PrcPlayProcessEnd          (void);
static void     PrcPlayProcessError        (void);
static void     PrcPlayDisconnectWheel     (void);

/*
*********************************************************************************************************
*                                           GLOBAL FUNCTIONS
*********************************************************************************************************
*/

// Инициализация модуля процесса.
void PrcInit(void) {
	// Клапан "Вода".
	pinMode(PRC_VALVE_PIN, OUTPUT);
	digitalWrite(PRC_VALVE_PIN, LOW);

	// Инициализация датчика.
	_prc_gauge_p.setParams(
		ParGetValuePar(PAR_SENSOR_MIN_CURRENT),
		ParGetValuePar(PAR_SENSOR_MAX_CURRENT),
		ParGetValuePar(PAR_SENSOR_MIN_VALUE),
		ParGetValuePar(PAR_SENSOR_MAX_VALUE)
	);

	// Инициализация Inflator.
	Prc_UpdateInflatorParams();

	_prc_df_serial.begin(9600, SERIAL_8N1, PRC_RX_PIN_DF_PALYER, PRC_TX_PIN_DF_PALYER);

	_prc_df_player.begin(_prc_df_serial, false, false);
	delay(30);
	_prc_df_player.volume(30);

	_prc_df_player.stop();
	delay(30);

	_prc_time_play_disconnect_wheel_ms_count = 0;
	_prc_previous_millis = millis();
}

// Основной обработчик модуля процесса.
void PrcMain(void) {
	uint32_t current_millis = millis();
	uint32_t tick_ms = (current_millis - _prc_previous_millis);
	InflatorState current_state;

	_prc_previous_millis = current_millis;

	// 1. Обновление данных датчика давления.
	Prc_RefreshGaugeP();

	// 2. Обновление параметров Inflator (могут измениться через меню).
	Prc_UpdateInflatorParams();

	// 3. Вызов process Inflator с текущим давлением.
	_prc_inflator.process(_prc_gauge_p.getPressure());

	// 4. Остановка процесса, если режим не работа.
	if (MenuGetMode() != JOB) {
		_prc_inflator.stop();
	}

	// 5. Проверка изменения состояния Inflator для обновления дисплея.
	current_state = _prc_inflator.getState();
	if (current_state != _prc_last_state) {
		if ((_prc_last_state == INFLATOR_WAIT_CONNECT) &&
		    ((current_state == INFLATOR_FIRST_INFLATION) || (current_state == INFLATOR_FIRST_BLEED))) {
			PrcPlayProcessBegin();
		}

		if (current_state == INFLATOR_WAIT_DISCONNECT) {
			_prc_time_play_disconnect_wheel_ms_count = 0;
			PrcPlayProcessEnd();
		}

		if (current_state == INFLATOR_ERROR) {
			PrcPlayProcessError();
		}

		ShowSetRefresh();
		_prc_last_state = current_state;
	}

	// 6. Управление клапанами на основе состояния Inflator.
	Prc_ControlValves();

	// 7. Управление клапаном "Вода".
	digitalWrite(PRC_VALVE_PIN, KeybIsPressed(KEYB_VALVE_IDX) ? HIGH : LOW);

	// 8. Управление повтором фразы "Отключите шланг от шины".
	if (current_state == INFLATOR_WAIT_DISCONNECT) {
		_prc_time_play_disconnect_wheel_ms_count += tick_ms;
		if (_prc_time_play_disconnect_wheel_ms_count >= PRC_TIME_PLAY_DISCONNECT_WHEEL_MS) {
			// Вышло время паузы между сообщениями.
			_prc_time_play_disconnect_wheel_ms_count = 0;
			PrcPlayDisconnectWheel();
		}
	} else {
		_prc_time_play_disconnect_wheel_ms_count = 0;
	}
}

// Немедленное обновление параметров Inflator.
void Prc_UpdateInflatorParamsNow(void) {
	uint32_t target_pressure;
	uint32_t max_time_ms;
	uint32_t stabil_time_ms;
	uint32_t connect_pressure;
	uint32_t accuracy;
	uint32_t min_inflation_ms;
	uint32_t max_inflation_ms;
	uint32_t min_bleed_ms;
	uint32_t max_bleed_ms;
	bool isolation_normally_open;
	bool auto_start_enabled;

	target_pressure = ParGetValuePar(PAR_TARGET_PRESSURE);
	if (target_pressure == 0) target_pressure = 250;

	// Перевод в миллисекунды.
	max_time_ms     = ParGetValuePar(PAR_MAX_TOTAL_INFLATION_TIME) * 60 * 1000;    // мин -> мс.
	stabil_time_ms  = ParGetValuePar(PAR_PRESSURE_STABIL_TIME) * 10;               // сек/100 -> мс.
	connect_pressure = ParGetValuePar(PAR_TIRE_CONNECTION_PRESSURE);
	accuracy        = ParGetValuePar(PAR_INFLATION_ACCURACY);

	// Время накачки и стравливания: сек/100 -> мс.
	min_inflation_ms = ParGetValuePar(PAR_MIN_INFLATION_TIME) * 10;
	max_inflation_ms = ParGetValuePar(PAR_MAX_INFLATION_TIME) * 10;
	min_bleed_ms     = ParGetValuePar(PAR_MIN_BLEED_TIME) * 10;
	max_bleed_ms     = ParGetValuePar(PAR_MAX_BLEED_TIME) * 10;

	isolation_normally_open = (ParGetValuePar(PAR_ISOLATION_VALVE_TYPE) == 1);
	auto_start_enabled      = (ParGetValuePar(PAR_AUTO_START_ENABLED) == 1);

	_prc_inflator.setParams(
		target_pressure,
		max_time_ms,
		stabil_time_ms,
		connect_pressure,
		accuracy,
		min_inflation_ms,
		max_inflation_ms,
		min_bleed_ms,
		max_bleed_ms,
		isolation_normally_open,
		auto_start_enabled
	);
}

// Получение объекта датчика давления.
GaugeP &PrcGetGaugeP(void) {
	return _prc_gauge_p;
}

// Получение объекта Inflator.
Inflator &PrcGetInflator(void) {
	return _prc_inflator;
}

/*
*********************************************************************************************************
*                                            LOCAL FUNCTIONS
*********************************************************************************************************
*/

// Обновление данных датчика давления.
static void Prc_RefreshGaugeP(void) {
	uint16_t current_mka;
	uint16_t current_ma100;

	// Получаем ток из Modbus (мкА).
	current_mka = ModbusGetModbus().getCurrent();

	// Переводим мкА -> мА/100 (4000 мкА = 4.00 мА = 400).
	current_ma100 = current_mka / 10;

	// Обновляем параметры калибровки (могут измениться через меню).
	_prc_gauge_p.setParams(
		ParGetValuePar(PAR_SENSOR_MIN_CURRENT),
		ParGetValuePar(PAR_SENSOR_MAX_CURRENT),
		ParGetValuePar(PAR_SENSOR_MIN_VALUE),
		ParGetValuePar(PAR_SENSOR_MAX_VALUE)
	);

	// Рассчитываем давление.
	_prc_gauge_p.calculate(current_ma100);
}

// Обновление параметров Inflator.
static void Prc_UpdateInflatorParams(void) {
	uint32_t target_pressure;
	uint32_t max_time_ms;
	uint32_t stabil_time_ms;
	uint32_t connect_pressure;
	uint32_t accuracy;
	uint32_t min_inflation_ms;
	uint32_t max_inflation_ms;
	uint32_t min_bleed_ms;
	uint32_t max_bleed_ms;
	bool isolation_normally_open;
	bool auto_start_enabled;

	target_pressure = ParGetValuePar(PAR_TARGET_PRESSURE);
	if (target_pressure == 0) target_pressure = 250;

	// Перевод в миллисекунды.
	max_time_ms     = ParGetValuePar(PAR_MAX_TOTAL_INFLATION_TIME) * 60 * 1000;    // мин -> мс.
	stabil_time_ms  = ParGetValuePar(PAR_PRESSURE_STABIL_TIME) * 10;               // сек/100 -> мс.
	connect_pressure = ParGetValuePar(PAR_TIRE_CONNECTION_PRESSURE);
	accuracy        = ParGetValuePar(PAR_INFLATION_ACCURACY);

	// Время накачки и стравливания: сек/100 -> мс.
	min_inflation_ms = ParGetValuePar(PAR_MIN_INFLATION_TIME) * 10;
	max_inflation_ms = ParGetValuePar(PAR_MAX_INFLATION_TIME) * 10;
	min_bleed_ms     = ParGetValuePar(PAR_MIN_BLEED_TIME) * 10;
	max_bleed_ms     = ParGetValuePar(PAR_MAX_BLEED_TIME) * 10;

	isolation_normally_open = (ParGetValuePar(PAR_ISOLATION_VALVE_TYPE) == 1);
	auto_start_enabled      = (ParGetValuePar(PAR_AUTO_START_ENABLED) == 1);

	_prc_inflator.setParams(
		target_pressure,
		max_time_ms,
		stabil_time_ms,
		connect_pressure,
		accuracy,
		min_inflation_ms,
		max_inflation_ms,
		min_bleed_ms,
		max_bleed_ms,
		isolation_normally_open,
		auto_start_enabled
	);
}

// Управление клапанами.
static void Prc_ControlValves(void) {
	uint8_t valve_state;

	// Получаем состояние клапанов от Inflator (уже с учетом инверсии).
	valve_state = _prc_inflator.getValveState();

	// Отправляем состояние клапанов в Modbus.
	ModbusGetModbus().setValveState(valve_state);
}

// Воспроизвести "Начало".
static void PrcPlayProcessBegin(void) {
	_prc_df_player.stop();
	delay(30);
	_prc_df_player.play(1);
}

// Воспроизвести "Конец".
static void PrcPlayProcessEnd(void) {
	_prc_df_player.stop();
	delay(30);
	_prc_df_player.play(2);
}

// Воспроизвести "Ошибка".
static void PrcPlayProcessError(void) {
	_prc_df_player.stop();
	delay(30);
	_prc_df_player.play(3);
}

// Воспроизвести "Отключите шланг от шины".
static void PrcPlayDisconnectWheel(void) {
	_prc_df_player.stop();
	delay(30);
	_prc_df_player.play(4);
}