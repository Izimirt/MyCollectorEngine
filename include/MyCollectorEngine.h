#pragma once

#include <Arduino.h>
#include "Structs.h"
#include "Const.h"

class MyCollectorEngine
{
    public:

        MyCollectorEngine(uint8_t firstPin,
                          uint8_t secondPin,
                          uint8_t enPin,
                          bool freeStay);

        MyCollectorEngine(uint8_t enPin,
                          bool freeStay);

        MyCollectorEngine();

        void SetEngine(uint8_t firstPin,
                       uint8_t secondPin,
                       uint8_t enPin,
                       bool freeStay);

        void SetEngine(uint8_t enPin,
                       bool freeStay);

        /// @param max_speed (min_speed) PWM
        static void SetMove(ce_move_t** setPtr,
                            uint8_t startSpeed,
                            uint8_t workSpeed,
                            uint8_t finishSpeed,
                            uint16_t accelerationTime_ms,
                            uint16_t decelerationTime_ms);
                        
        static void SetTime(ce_time_t** setPtr,
                            uint32_t time_ms,
                            uint32_t undertime_ms = 0,
                            uint32_t overtime_ms = 0);

        static void SetSerial(HardwareSerial* Serial = nullptr, uint32_t baudRate = 9600);

        void SetErrorHandler(void (*ExError)(void*), bool ignoreCommonExError = false);

        static void SetCommonErrorHandler(void (*ExError)(void*));

        /// @param interrupter Как правило "PinObject.AntirattleSensor() > time"
        bool Move(ce_dir_t dir,
                  ce_move_t* mv,
                  ce_time_t* tm,
                  int8_t interrupter = -1);

        bool ChangeSpeed(uint8_t dstSpeed, uint32_t time_ms);

        void SetCurrentSpeed(ce_dir_t dir, uint8_t speed);

        void Stop();

        static void StopAll();

        void Refresh();

        static void RefreshAll();

        void CleanError();

        static void CleanStaticError();

        static void CleanAllErrors();

        /// @return in BIN (младшие три бита это номер ошибки, начиная с 1, старшие 5 бит это ID двигателя, начиная с 1)
        /// Примеры:
        /// 0b00011001 - ошибка номер 1, двигатель с ID = 3
        /// 0b000010010 - ошибка номер 2, двигатель с ID = 1
        uint8_t GetError();

        /// Пример:
        /// 0b00000100 - ошибка номер 4, общая, ID = 0
        static uint8_t GetStaticError();

        bool GetMove();

        bool GetFinish();

        static bool GetFinishAll();

        uint32_t GetCurrentTime();

        uint8_t GetCurrentSpeed();

        uint8_t GetID();

    private:

        void InternalSetCurrentSpeed(ce_dir_t dir, uint8_t speed);

        bool InternalChangeSpeed(ce_accel_t* accel, bool refresh);

        static void CountAccel(ce_accel_t** accelPtr, uint8_t bgnSpeed,uint8_t dstSpeed, uint32_t time_ms);

        static void Error(ce_err_t error, MyCollectorEngine* unit = nullptr);
            
        uint8_t firstPin;
        uint8_t secondPin;
        uint8_t enPin;
        bool freeStay;
        bool externalDirectionControl;

        uint32_t currentTime = 0;
        uint8_t speed;
        uint32_t startTime = 0;
        uint32_t previousMs;
        uint16_t timer = 0;

        bool moveFlag = false;
        bool finishFlag = false;
        bool manualFlag = false;
        bool stopFlag;

        uint8_t prevDstSpeed = 0;
        uint32_t prevTime_ms = 0;
        bool accelSuccess = false;
        ce_accel_t* ptrTmpAccel = nullptr;
        ce_phase_t phase = START;

        uint8_t errorCommand = 0;
        static uint8_t staticErrorCommand;
        void (*ExError)(void*) = nullptr;
        static void (*CommonExError)(void*);
        bool ignoreCommonExError = false;

        uint8_t ID;
        static uint8_t numEngines;

        MyCollectorEngine* ptrOnOther;
        static MyCollectorEngine* currentPtr;

        static HardwareSerial* MySerial;
};