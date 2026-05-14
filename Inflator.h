/*
*********************************************************************************************************
*
*                   (c) Copyright 2003-2026, INITEC, Ekaterinburg. Russia.
*                                    All Rights Reserved
*
*
* Project     : Inflator
*
* Filemane    : Inflator.h
*
* Target      : ESP32
* For         : Arduino
*
* Description : Класс управления накачкой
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

#ifndef _INFLATOR_H
#define _INFLATOR_H

/*
*********************************************************************************************************
*                                              INCLUDES
*********************************************************************************************************
*/

#include <stdint.h>

/*
*********************************************************************************************************
*                                              CONSTANTS
*********************************************************************************************************
*/

// Время для определения подключения колеса (мс).
#define  INFLATOR_WHEEL_CONNECTED_TIME_MS    2000

// Первая пробная накачка (мс).
#define  INFLATOR_FIRST_INFLATION_TIME_MS    2000

// Первое пробное стравливание (мс).
#define  INFLATOR_FIRST_BLEED_TIME_MS        2000

// Время удерживания клапанов закрытыми перед стартом (мс).
#define  ISOLATION_TIME_MS                   1000

// Биты состояния клапанов.
#define  INFLATOR_VALVE_BLEED                0x01
#define  INFLATOR_VALVE_INFLATION            0x02
#define  INFLATOR_VALVE_ISOLATION            0x04

/*
*********************************************************************************************************
*                                            GLOBAL MACROS
*********************************************************************************************************
*/

/*
*********************************************************************************************************
*                                          GLOBAL DATA TYPES
*********************************************************************************************************
*/

// Состояния автомата.
typedef enum {
	INFLATOR_WAIT_CONNECT,          // Ожидание подключения колеса.
	INFLATOR_WAIT_ISOLATION,        // Ожидание изоляции перед стартом.
	INFLATOR_WAIT_DISCONNECT,       // Ожидание отключения колеса.
	INFLATOR_FIRST_INFLATION,       // Первая пробная накачка.
	INFLATOR_FIRST_BLEED,           // Первое пробное стравливание.
	INFLATOR_STABILIZATION,         // Стабилизация давления.
	INFLATOR_MEASURE,               // Измерение давления.
	INFLATOR_INFLATION,             // Очередная накачка.
	INFLATOR_BLEED,                 // Очередное стравливание.
	INFLATOR_COMPLETE,              // Целевое давление достигнуто.
	INFLATOR_ERROR                  // Ошибка (превышено максимальное время).
} INFLATOR_STATE_E;

/*
*********************************************************************************************************
*                                           GLOBAL VARIABLES
*********************************************************************************************************
*/

/*
*********************************************************************************************************
*                                               EXTERNALS
*********************************************************************************************************
*/

/*
*********************************************************************************************************
*                                      GLOBAL FUNCTION PROTOTYPES
*********************************************************************************************************
*/

// Класс управления накачкой.
class Inflator {
public:
	// Конструктор.
	Inflator();

	// Установка параметров.
	void     setParams(uint32_t target_pressure,
	                   uint32_t max_time_ms, uint32_t stabil_time_ms,
	                   uint32_t connect_pressure, uint32_t accuracy,
	                   uint32_t min_inflation_ms, uint32_t max_inflation_ms,
	                   uint32_t min_bleed_ms, uint32_t max_bleed_ms,
	                   bool isolation_normally_open,
	                   bool auto_start_enabled);

	// Запуск процесса накачки.
	void     start(void);

	// Остановка процесса накачки.
	void     stop(void);

	// Основной обработчик (вызывается в цикле).
	void     process(uint32_t current_pressure);

	// Getters.
	INFLATOR_STATE_E getState(void) const         { return _state; }
	uint32_t    	 getCurrentPressure(void) const { return _current_pressure; }
	uint32_t         getWheelPressure(void) const   { return _wheel_pressure; }
	uint32_t         getTargetPressure(void) const  { return _target_pressure; }
	uint32_t         getPressureAtStart(void) const { return _pressure_at_start; }
	uint8_t          getProgressPercent(void);
	uint8_t          getValveState(void) const;
	bool             isComplete(void) const         { return (_state == INFLATOR_COMPLETE); }
	bool             isError(void) const            { return (_state == INFLATOR_ERROR); }

	// Последние рассчитанные времена.
	uint32_t  getLastInflationTimeMs(void) const { return _last_inflation_time_ms; }
	uint32_t  getLastBleedTimeMs(void) const     { return _last_bleed_time_ms; }

private:
	// Обновление общее.
	void     refresh(uint32_t tick_ms);

	// Обновление ошибки максимального времени.
	void     refreshMaxTimeError(uint32_t tick_ms);

	// Обновление флага подключения колеса.
	void     refreshWheelConnected(uint32_t tick_ms);

	// Обновления состояния автомата.
	void     refreshStateMachine(uint32_t tick_ms);

	// Обновление состояния клапанов.
	void     updateValveState(void);

	// Начать стабилизацию.
	void     beginStabil(void);

	// Принять решение о действии с давлением.
	void     decidePressureAction(void);

	// Расчет следующей порции накачки.
	uint32_t calculateNextInflationTime(void);

	// Расчет следующей порции стравливания.
	uint32_t calculateNextBleedTime(void);

	// Параметры
	uint32_t    _target_pressure;
	uint32_t    _max_time_ms;
	uint32_t    _stabil_time_ms;
	uint32_t    _connect_pressure;
	uint32_t    _accuracy;
	uint32_t    _min_inflation_ms;
	uint32_t    _max_inflation_ms;
	uint32_t    _min_bleed_ms;
	uint32_t    _max_bleed_ms;
	bool        _isolation_normally_open;
	bool        _auto_start_enabled;

	// Состояние
	INFLATOR_STATE_E    _state;                 // Текущий режим.
	uint32_t            _current_pressure;      // Текущее давление.
	uint32_t            _wheel_pressure;        // Давление в колесе.
	uint32_t            _wheel_pressure_old;    // Давление в колесе предыдущее.
	uint32_t            _pressure_at_start;     // Давление на старте.

	// Таймеры процесса
	uint32_t            _max_time_ms_count;     // Счетчик полного цикла накачки.

	// Статистика для адаптации
	uint32_t            _last_inflation_time_ms;    // Предыдущее время накачки.
	uint32_t            _last_bleed_time_ms;        // Предыдущее время стравливания.
	bool                _was_first_inflation;       // Было первое накачивание.
	bool                _was_first_bleed;           // Было первое стравливание.

	// Текущие времена
	uint32_t            _inflation_time_ms;         // Время накачки.
	uint32_t            _bleed_time_ms;             // Время стравливания.

	// Счетчики
	uint32_t            _inflation_time_ms_count;   // Счетчик времени накачки.
	uint32_t            _bleed_time_ms_count;       // Счетчик времени стравливания.
	uint32_t            _stabil_time_ms_count;      // Счетчик времени стабилизации.
	uint32_t            _isolation_time_ms_count;   // Счетчик времени изоляции.

	// Антидребезг подключения колеса
	bool                _wheel_connected;               // Флаг текущий.
	bool                _wheel_connected_old;           // Флаг предыдущий.
	bool                _wheel_connected_hold;          // Флаг захваченный.
	bool                _wheel_connected_hold_old;      // Флаг захваченный предыдущий.
	uint32_t            _wheel_connected_time_ms_count; // Счетчик определения подключения.

	// Клапаны
	uint8_t             _valve_state_raw;               // Прямая логика.

	uint32_t            _previous_millis;
};

#endif