#pragma once

#include <Arduino.h>

class MyCollectorEngine
{
    public:

        MyCollectorEngine(uint16_t firstPin,
                          uint16_t secondPin,
                          uint16_t enPin,
                          bool freeStay,
                          void (*Error)(void*) = nullptr);

        MyCollectorEngine(uint16_t enPin,
                          bool freeStay,
                          void (*Error)(void*) = nullptr);

        MyCollectorEngine();

        void SetEngine(uint16_t firstPin,
                       uint16_t secondPin,
                       uint16_t enPin,
                       bool freeStay,
                       void (*Error)(void*) = nullptr);

        void SetEngine(uint16_t enPin,
                       bool freeStay,
                       void (*Error)(void*) = nullptr);

        /// @param max_speed (min_speed) PWM
        void SetMove(uint16_t min_speed,
                     uint16_t max_speed,
                     uint16_t acceleration_time_msec,
                     uint32_t time_msec = 0,
                     uint16_t undertime_msec = 0,
                     uint16_t overtime_msec = 0, 
                     uint8_t set_number = 0);

        /// @param interrupter Как правило "PinObject.AntirattleSensor() > time"
        bool Move(bool direction,
                  int8_t set_number,
                  int8_t interrupter = -1);

        /// @param speed 0 - 255
        void ManualMove(bool direction,
                        uint8_t speed);

        void Stop();

        static void StopAll();

        void Refresh();

        static void RefreshAll();

        void CleanError();

        /// @return in BIN (младшие три бита это номер ошибки, начиная с 1, старшие 5 бит это ID двигателя, начиная с 1)
        /// Примеры:
        /// 0b00011001 - ошибка номер 1, двигатель с ID = 3
        /// 0b000010010 - ошибка номер 2, двигатель с ID = 1
        uint8_t GetError();

        bool GetMove();

        bool GetFinish();

        static bool GetFinishAll();

        uint32_t GetCurrentTime();

        uint16_t GetSpeed();

        uint8_t GetID();

    private:
        
        typedef enum
        {
            UNDER = 0b1,
            OVER = 0b10
        } err_t;

        uint8_t SetError(err_t error);
            
        uint16_t firstPin;
        uint16_t secondPin;
        uint16_t enPin;
        bool freeStay;
        bool externalDirectionControl;

        uint8_t errorCommand = 0;
        uint32_t currentTime = 0;
        uint16_t speed;
        uint32_t start_time = 0;
        uint32_t previous_millis;
        uint16_t timer = 0;

        bool moveFlag = false;
        bool finishFlag = false;
        bool manualFlag = false;
        static bool stopFlag;

        void (*Error)(void*) = nullptr;

        struct Settings
        {
            uint16_t minSpeed;
            uint16_t maxSpeed;
            uint16_t millisStep;
            uint32_t timeMsec;
            uint16_t accelerationTimeMsec;
            uint16_t undertimeMsec;
            uint16_t overtimeMsec;
        };
        Settings Set[10];

        uint8_t ID;
        static uint8_t numEngines;


        MyCollectorEngine* ptrOnOther;
        static MyCollectorEngine* currentPtr;
        static MyCollectorEngine* unitPtr;
};