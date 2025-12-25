#include "MyCollectorEngine.h"

MyCollectorEngine* MyCollectorEngine::currentPtr = nullptr;

void (*MyCollectorEngine::CommonExError)(void*) = nullptr;

HardwareSerial* MyCollectorEngine::MySerial = nullptr;

uint8_t MyCollectorEngine::staticErrorCommand = 0;

uint8_t MyCollectorEngine::numEngines = 0;

void MyCollectorEngine::InternalSetCurrentSpeed(ce_dir_t dir, uint8_t speed)
{
    if(!externalDirectionControl)
    {
        if(dir == FWD)
            digitalWrite(firstPin, true);
        else
            digitalWrite(secondPin, true);
    }
    this->speed = speed;
    analogWrite(enPin,speed);
}

bool MyCollectorEngine::InternalChangeSpeed(ce_accel_t* accel, bool refresh)
{
    if(refresh)
    {
        moveFlag = true;

        if(accel->period_ms == 0)   // no acceleration
        {
            speed = accel->dstSpeed;
            accelSuccess = true;
            return 1;
        }

        accelSuccess = false;
        speed = accel->bgnSpeed;
        previousMs = millis();
    }

    if(accelSuccess)
        return 1;

    uint32_t ms = millis();
    if(previousMs > ms)
        previousMs = ms;
    if(ms >= previousMs + accel->period_ms)
    {
        if(speed != accel->dstSpeed)
        {
            accel->dstSpeed > accel->bgnSpeed ? speed++ : speed--;
            analogWrite(enPin,speed);
        }
        else
            accelSuccess = true;

        previousMs = ms;  
    }
    return accelSuccess;
}

void MyCollectorEngine::CountAccel(ce_accel_t** accelPtr, uint8_t bgnSpeed, uint8_t dstSpeed, uint32_t time_ms)
{
    if(*accelPtr == nullptr)
        *accelPtr = new ce_accel_t {};

    (*accelPtr)->bgnSpeed = bgnSpeed;
    (*accelPtr)->dstSpeed = dstSpeed;
    (*accelPtr)->time_ms = time_ms;
    if(bgnSpeed == dstSpeed)
        (*accelPtr)->period_ms = 0;
    else
        (*accelPtr)->period_ms = time_ms / abs(bgnSpeed - dstSpeed);
}

void MyCollectorEngine::Error(ce_err_t error, MyCollectorEngine *unit)
{
    uint8_t err = (uint8_t)error;
    if(unit != nullptr)
    {
        err |= unit->ID << 3;
        unit->errorCommand = err;
    }
    else
        staticErrorCommand = err;

    if(MySerial != nullptr)
    {
        MySerial->print("COLLECTOR_ENGINE_ERROR_");
        MySerial->println(err,BIN);
    }

    if(unit == nullptr)
    {
        if(CommonExError != nullptr)
            CommonExError(nullptr);
    }
    else
    {
        if(unit->ExError != nullptr)
            unit->ExError(unit);
        if(!(unit->ignoreCommonExError))
            if(CommonExError != nullptr)
                CommonExError(unit);
    }
}