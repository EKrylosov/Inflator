/*
*********************************************************************************************************
*
*                   (c) Copyright 2003-2026, INITEC, Ekaterinburg. Russia.
*                                    All Rights Reserved
*
*
* Project     : Inflator
*
* Filemane    : Inflator.cpp
*
* Target      : ESP32
* For         : Arduino
*
* Description : Реализация класса управления накачкой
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

#include <Arduino.h>
#include "Inflator.h"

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

/*
*********************************************************************************************************
*                                           GLOBAL FUNCTIONS
*********************************************************************************************************
*/

// Конструктор.
Inflator::Inflator()
	: _target_pressure(0)
	, _max_time_ms(300000)
	, _stabil_time_ms(1000)
	, _connect_pressure(50)
	, _accuracy(5)
	, _min_inflation_ms(100)
	, _max_inflation_ms(2000)
	, _min_bleed_ms(100)
	, _max_bleed_ms(2000)
	, _isolation_normally_open(false)
	, _auto_start_enabled(true)
	, _state(INFLATOR_WAIT_CONNECT)
	, _current_pressure(0)
	, _wheel_pressure(0)
	, _wheel_pressure_old(0)
	, _pressure_at_start(0)
	, _max_time_ms_count(0)
	, _last_inflation_time_ms(0)
	, _last_bleed_time_ms(0)
	, _was_first_inflation(false)
	, _was_first_bleed(false)
	, _inflation_time_ms(0)
	, _bleed_time_ms(0)
	, _inflation_time_ms_count(0)
	, _bleed_time_ms_count(0)
	, _stabil_time_ms_count(0)
	, _isolation_time_ms_count(0)
	, _wheel_connected(false)
	, _wheel_connected_old(false)
	, _wheel_connected_hold(false)
	, _wheel_connected_hold_old(false)
	, _wheel_connected_time_ms_count(0)
	, _valve_state_raw(0)
	, _previous_millis(0)
{
	_previous_millis = millis();
	updateValveState();
}

// Установка параметров.
void Inflator::setParams(uint32_t target_pressure,
                         uint32_t max_time_ms, uint32_t stabil_time_ms,
                         uint32_t connect_pressure, uint32_t accuracy,
                         uint32_t min_inflation_ms, uint32_t max_inflation_ms,
                         uint32_t min_bleed_ms, uint32_t max_bleed_ms,
                         bool isolation_normally_open,
                         bool auto_start_enabled) {
	_target_pressure = target_pressure;
	_max_time_ms = max_time_ms;
	_stabil_time_ms = stabil_time_ms;
	_connect_pressure = connect_pressure;
	_accuracy = accuracy;
	_min_inflation_ms = min_inflation_ms;
	_max_inflation_ms = max_inflation_ms;
	_min_bleed_ms = min_bleed_ms;
	_max_bleed_ms = max_bleed_ms;
	_isolation_normally_open = isolation_normally_open;
	_auto_start_enabled = auto_start_enabled;
}

// Запуск процесса накачки.
void Inflator::start(void) {
	// Сбрасываем все счетчики времени.
	_max_time_ms_count        = 0;
	_inflation_time_ms_count  = 0;
	_bleed_time_ms_count      = 0;
	_stabil_time_ms_count     = 0;
	_isolation_time_ms_count  = 0;

	_pressure_at_start   = _current_pressure;    // Запоминаем давление на старте.
	_wheel_pressure      = _current_pressure;    // Считаем что это давление в колесе.
	_wheel_pressure_old  = _current_pressure;    // Предыдущее давление в колесе.

	_was_first_inflation  = false;               // Первого накачивания еще не было.
	_was_first_bleed     = false;                // Первого стравливания еще не было.

	_state = INFLATOR_WAIT_ISOLATION;            // Ждем для правильной изоляции манометра.
}

// Остановка процесса накачки.
void Inflator::stop(void) {
	_state = INFLATOR_WAIT_CONNECT;
	_max_time_ms_count        = 0;
	_inflation_time_ms_count  = 0;
	_bleed_time_ms_count      = 0;
	_stabil_time_ms_count     = 0;

	_was_first_inflation  = false;
	_was_first_bleed      = false;
}

// Основной обработчик.
void Inflator::process(uint32_t current_pressure) {
	uint32_t current_millis = millis();
	uint32_t tick_ms = (current_millis - _previous_millis);
	_previous_millis = current_millis;

	_current_pressure = current_pressure;
	refresh(tick_ms);
}

// Обновление общее.
void Inflator::refresh(uint32_t tick_ms) {
	refreshMaxTimeError(tick_ms);      // Обновление ошибки максимального времени.
	refreshWheelConnected(tick_ms);    // Обновление флага подключения колеса.
	refreshStateMachine(tick_ms);      // Обновления состояния автомата.
	updateValveState();                // Обновление состояния клапанов.
}

// Обновление ошибки максимального времени накачки.
void Inflator::refreshMaxTimeError(uint32_t tick_ms) {
	if ((_state == INFLATOR_WAIT_ISOLATION)
	 || (_state == INFLATOR_FIRST_INFLATION)
	 || (_state == INFLATOR_FIRST_BLEED)
	 || (_state == INFLATOR_STABILIZATION)
	 || (_state == INFLATOR_MEASURE)
	 || (_state == INFLATOR_INFLATION)
	 || (_state == INFLATOR_BLEED)) {
		// Рабочие режимы.
		_max_time_ms_count += tick_ms;
		if (_max_time_ms_count >= _max_time_ms) {
			_max_time_ms_count = 0;
			_state = INFLATOR_ERROR;
		}
	}
}

// Обновление флага подключения колеса.
void Inflator::refreshWheelConnected(uint32_t tick_ms) {
	_wheel_connected = _current_pressure >= _connect_pressure;

	// Определяем изменение состояния текущего.
	if (_wheel_connected != _wheel_connected_old) {
		// Состояние изменилось.
		_wheel_connected_time_ms_count = 0;
	}
	_wheel_connected_old = _wheel_connected;

	// Выжидаем время для захвата состояния.
	if (_wheel_connected_time_ms_count < INFLATOR_WHEEL_CONNECTED_TIME_MS) {
		_wheel_connected_time_ms_count += tick_ms;
		if (_wheel_connected_time_ms_count >= INFLATOR_WHEEL_CONNECTED_TIME_MS) {
			// Вышло время для захвата.
			_wheel_connected_hold = _wheel_connected;
		}
	}

	// Определяем изменение состояния захваченного.
	if (_wheel_connected_hold != _wheel_connected_hold_old) {
		// Изменилось захваченное состояние.
		switch (_state) {
		case INFLATOR_WAIT_CONNECT:
			// Ждем подключения.
			if (_wheel_connected_hold) {
				// Подключили.
				if (_auto_start_enabled) {
					// Включен автозапуск.
					start();    // Запускаем.
				}
			}
			break;

		case INFLATOR_WAIT_DISCONNECT:
			// Ждем отключения.
			if (!_wheel_connected_hold) {
				// Отключили.
				stop();     // Останавливаем.
			}
			break;
		}
	}
	_wheel_connected_hold_old = _wheel_connected_hold;
}

// Начать стабилизацию.
void Inflator::beginStabil(void) {
	_stabil_time_ms_count = 0;
	_state = INFLATOR_STABILIZATION;
}

// Процент выполнения (0-100).
uint8_t Inflator::getProgressPercent(void) {
	uint32_t current = _wheel_pressure;
	uint32_t target  = _target_pressure;
	uint32_t start   = _pressure_at_start;
	uint32_t percent;

	if (target == 0) return 0;

	// Случай: снижение давления (start > target).
	if (start > target) {
		if (current <= target) return 100;            // достигли целевого.
		if (current >= start) return 0;               // ещё не начали снижать.
		percent = ((start - current) * 100) / (start - target);
		if (percent > 100) percent = 100;
		return (uint8_t)percent;
	}

	// Случай: повышение давления (start <= target).
	if (start >= target) return 0;                    // защита от деления на ноль.
	if (current >= target) return 100;
	if (current <= start) return 0;

	percent = ((current - start) * 100) / (target - start);
	if (percent > 100) percent = 100;

	return (uint8_t)percent;
}

// Обновление состояния клапанов.
void Inflator::updateValveState(void) {
	bool inflation  = false;
	bool bleed      = false;
	bool isolation  = false;

	switch (_state) {
	case INFLATOR_WAIT_CONNECT:
	case INFLATOR_WAIT_DISCONNECT:
		isolation = true;
		break;

	case INFLATOR_FIRST_INFLATION:
	case INFLATOR_INFLATION:
		inflation = true;
		break;

	case INFLATOR_FIRST_BLEED:
	case INFLATOR_BLEED:
		bleed = true;
		break;

	case INFLATOR_ERROR:
		isolation = true;
		break;

	default:
		break;
	}

	_valve_state_raw = 0;
	if (bleed)      _valve_state_raw |= INFLATOR_VALVE_BLEED;
	if (inflation)  _valve_state_raw |= INFLATOR_VALVE_INFLATION;
	if (isolation)  _valve_state_raw |= INFLATOR_VALVE_ISOLATION;
}

// Получение состояния клапанов (с учётом normally open).
uint8_t Inflator::getValveState(void) const {
	uint8_t state = _valve_state_raw;

	if (_isolation_normally_open) {
		state ^= INFLATOR_VALVE_ISOLATION;
	}

	return state;
}

// Обновления состояния автомата.
void Inflator::refreshStateMachine(uint32_t tick_ms) {
	switch (_state) {
	case INFLATOR_WAIT_CONNECT:
		break;

	case INFLATOR_WAIT_ISOLATION:
		_isolation_time_ms_count += tick_ms;
		if (_isolation_time_ms_count >= ISOLATION_TIME_MS) {
			_isolation_time_ms_count = 0;
			decidePressureAction();        // Решаем что будем делать.
		}
		break;

	case INFLATOR_WAIT_DISCONNECT:
		break;

	case INFLATOR_FIRST_INFLATION:
		_inflation_time_ms_count += tick_ms;
		if (_inflation_time_ms_count >= _inflation_time_ms) {
			// Вышло время первой накачки.
			_was_first_inflation      = true;
			_last_inflation_time_ms   = _inflation_time_ms_count;
			_inflation_time_ms_count  = 0;
			beginStabil();                 // Переходим к стабилизации.
		}
		break;

	case INFLATOR_FIRST_BLEED:
		_bleed_time_ms_count += tick_ms;
		if (_bleed_time_ms_count >= _bleed_time_ms) {
			// Вышло время первого стравливания.
			_was_first_bleed         = true;
			_last_bleed_time_ms      = _bleed_time_ms_count;
			_bleed_time_ms_count     = 0;
			beginStabil();                 // Переходим к стабилизации.
		}
		break;

	case INFLATOR_STABILIZATION:
		_stabil_time_ms_count += tick_ms;
		if (_stabil_time_ms_count >= _stabil_time_ms) {
			// Вышло время стабилизации.
			_stabil_time_ms_count = 0;
			_state = INFLATOR_MEASURE;     // Переходим к измерению.
		}
		break;

	case INFLATOR_MEASURE:
		_wheel_pressure_old  = _wheel_pressure;          // Фиксируем предыдущее давление.
		_wheel_pressure      = _current_pressure;        // Фиксируем новое давление.
		decidePressureAction();                          // Решаем что будем делать.
		break;

	case INFLATOR_INFLATION:
		_inflation_time_ms_count += tick_ms;
		if (_inflation_time_ms_count >= _inflation_time_ms) {
			// Вышло время накачки.
			_last_inflation_time_ms   = _inflation_time_ms_count;
			_inflation_time_ms_count  = 0;
			beginStabil();                                 // Переходим к стабилизации.
		}
		break;

	case INFLATOR_BLEED:
		_bleed_time_ms_count += tick_ms;
		if (_bleed_time_ms_count >= _bleed_time_ms) {
			// Вышло время стравливания.
			_last_bleed_time_ms      = _bleed_time_ms_count;
			_bleed_time_ms_count     = 0;
			beginStabil();                                 // Переходим к стабилизации.
		}
		break;

	case INFLATOR_COMPLETE:
		// Все готово.
		_state = INFLATOR_WAIT_DISCONNECT;                 // Ждем отключения.
		break;

	case INFLATOR_ERROR:
		break;
	}
}

// Принять решение о действии с давлением.
void Inflator::decidePressureAction(void) {
	uint32_t target_min;
	uint32_t target_max;

	target_min = (_target_pressure > _accuracy) ? (_target_pressure - _accuracy) : 0;
	target_max = _target_pressure + _accuracy;

	// Проверка на необходимость накачки.
	if ((_wheel_pressure >= target_min) && (_wheel_pressure <= target_max)) {
		// Укладываемся в нужную точность.
		_state = INFLATOR_COMPLETE;     // Готово.
	} else {
		// Решаем что будем делать: накачивать или стравливать.
		if (_wheel_pressure < _target_pressure) {
			// Нужно накачивать.
			if (!_was_first_inflation) {
				// Не было первого накачивания.
				_inflation_time_ms = INFLATOR_FIRST_INFLATION_TIME_MS;
				_inflation_time_ms_count = 0;
				_state = INFLATOR_FIRST_INFLATION;      // Переходим к первому накачиванию.
			} else {
				// Уже было первое накачивание.
				_inflation_time_ms = calculateNextInflationTime();
				_inflation_time_ms_count = 0;
				_state = INFLATOR_INFLATION;            // Переходим к очередному накачиванию.
			}
		} else {
			// Нужно стравливать.
			if (!_was_first_bleed) {
				// Не было первого стравливания.
				_bleed_time_ms = INFLATOR_FIRST_BLEED_TIME_MS;
				_bleed_time_ms_count = 0;
				_state = INFLATOR_FIRST_BLEED;          // Переходим к первому стравливанию.
			} else {
				// Уже было первое стравливание.
				_bleed_time_ms = calculateNextBleedTime();
				_bleed_time_ms_count = 0;
				_state = INFLATOR_BLEED;                // Переходим к очередному стравливанию.
			}
		}
	}
}

// Расчет времени следующей порции накачки.
uint32_t Inflator::calculateNextInflationTime(void) {
	// Проверки корректности данных.
	if (_wheel_pressure_old >= _wheel_pressure) {
		return _min_inflation_ms;  // данные некорректны - делаем минимальную накачку.
	}

	if (_current_pressure >= _target_pressure) {
		return 0;  // цель достигнута.
	}

	if (_last_inflation_time_ms == 0) {
		return _min_inflation_ms;  // нет данных о времени - делаем минимальную накачку.
	}

	// Рассчитываем скорость накачки (давление в единицу времени).
	uint32_t pressure_delta = _wheel_pressure - _wheel_pressure_old;
	uint32_t time_delta = _last_inflation_time_ms;

	// Оставшееся давление до цели.
	uint32_t remaining_pressure = _target_pressure - _current_pressure;

	// Время = (оставшееся_давление * время_накачки) / прирост_давления.
	uint64_t time_needed = ((uint64_t)remaining_pressure * time_delta) / pressure_delta;

	// Ограничиваем минимальным временем.
	if (time_needed < _min_inflation_ms) {
		time_needed = _min_inflation_ms;
	}

	// Ограничиваем максимальным временем.
	if (time_needed > _max_inflation_ms) {
		time_needed = _max_inflation_ms;
	}

	return (uint32_t)time_needed;
}

// Расчет времени следующей порции стравливания.
uint32_t Inflator::calculateNextBleedTime(void) {
	// Проверки корректности данных (при стравливании давление должно падать).
	if (_wheel_pressure_old <= _wheel_pressure) {
		return _min_bleed_ms;  // давление не упало - делаем минимальное стравливание.
	}

	if (_current_pressure <= _target_pressure) {
		return 0;  // цель достигнута.
	}

	if (_last_bleed_time_ms == 0) {
		return _min_bleed_ms;  // нет данных о времени - делаем минимальное стравливание.
	}

	// Рассчитываем скорость стравливания (падение давления в единицу времени).
	uint32_t pressure_delta = _wheel_pressure_old - _wheel_pressure;  // на сколько упало давление.
	uint32_t time_delta = _last_bleed_time_ms;                         // длительность стравливания.

	// Превышение давления над целью.
	uint32_t excess_pressure = _current_pressure - _target_pressure;

	// Время = (превышение_давления * время_стравливания) / падение_давления.
	uint64_t time_needed = ((uint64_t)excess_pressure * time_delta) / pressure_delta;

	// Ограничиваем минимальным временем.
	if (time_needed < _min_bleed_ms) {
		time_needed = _min_bleed_ms;
	}

	// Ограничиваем максимальным временем.
	if (time_needed > _max_bleed_ms) {
		time_needed = _max_bleed_ms;
	}

	return (uint32_t)time_needed;
}

/*
*********************************************************************************************************
*                                            LOCAL FUNCTIONS
*********************************************************************************************************
*/