#include "MyCollectorEngine.h"

MyCollectorEngine::MyCollectorEngine(uint8_t firstPin, uint8_t secondPin, uint8_t enPin, bool freeStay)
{
    SetEngine(firstPin,secondPin,enPin,freeStay);
}

MyCollectorEngine::MyCollectorEngine(uint8_t enPin, bool freeStay) : MyCollectorEngine()
{
    SetEngine(enPin,freeStay);
}

MyCollectorEngine::MyCollectorEngine()
{
    ptrOnOther = currentPtr;
    currentPtr = this;
    numEngines++;
    ID = numEngines;
}

void MyCollectorEngine::SetEngine(uint8_t firstPin, uint8_t secondPin, uint8_t enPin, bool freeStay)
{
    this->firstPin = firstPin;
    this->secondPin = secondPin;
    this->enPin = enPin;
    this->freeStay = freeStay;
    externalDirectionControl = false;
    pinMode(firstPin, OUTPUT);
    pinMode(secondPin, OUTPUT);
    pinMode(enPin, OUTPUT);
    digitalWrite(firstPin, false);
    digitalWrite(secondPin, false);
    if(freeStay)
        digitalWrite(enPin, false);
    else
        digitalWrite(enPin, true);
}

void MyCollectorEngine::SetEngine(uint8_t enPin, bool freeStay)
{
    this->enPin = enPin;
    this->freeStay = freeStay;
    externalDirectionControl = true;
    pinMode(enPin, OUTPUT);
    if(freeStay)
        digitalWrite(enPin, false);
    else
        digitalWrite(enPin, true);
}

void MyCollectorEngine::SetMove(ce_move_t** setPtr,uint8_t startSpeed,uint8_t workSpeed,uint8_t finishSpeed,uint16_t accelerationTime_ms,uint16_t decelerationTime_ms)
{
    if(*setPtr == nullptr)
    {
        *setPtr = new ce_move_t;
        (*setPtr)->startAccel = new ce_accel_t{};
        (*setPtr)->finishAccel = new ce_accel_t{};  
    }

    (*setPtr)->startAccel->bgnSpeed = startSpeed;
    (*setPtr)->startAccel->dstSpeed = workSpeed;
    (*setPtr)->startAccel->time_ms = accelerationTime_ms;
    (*setPtr)->startAccel->period_ms = accelerationTime_ms / abs(workSpeed - startSpeed);
    (*setPtr)->finishAccel->bgnSpeed = workSpeed;
    (*setPtr)->finishAccel->dstSpeed = finishSpeed;
    (*setPtr)->finishAccel->time_ms = decelerationTime_ms;
    (*setPtr)->finishAccel->period_ms = decelerationTime_ms / abs(workSpeed - finishSpeed);
}

void MyCollectorEngine::SetTime(ce_time_t **setPtr, uint32_t time_ms, uint32_t undertime_ms, uint32_t overtime_ms)
{
    if(*setPtr == nullptr)
        *setPtr = new ce_time_t;
    (*setPtr)->time_ms = time_ms;
    (*setPtr)->undertime_ms = undertime_ms;
    (*setPtr)->overtime_ms = overtime_ms;
}

void MyCollectorEngine::SetSerial(HardwareSerial *Serial, uint32_t baudRate)
{
    MySerial = Serial;
    MySerial->begin(baudRate);
}

void MyCollectorEngine::SetErrorHandler(void (*ExError)(void *), bool ignoreCommonExError)
{
    this->ExError = ExError;
    this->ignoreCommonExError = ignoreCommonExError;
}

void MyCollectorEngine::SetCommonErrorHandler(void (*ExError)(void *))
{
    CommonExError = ExError;
}

bool MyCollectorEngine::Move(ce_dir_t dir, ce_move_t* mv, ce_time_t* tm, int8_t interrupter = -1)
{
    if(manualFlag)
        return 0;

    if(stopFlag)
        return 0;

    if(errorCommand)
        return 0;

    if(finishFlag)
        return 1;

    bool refresh = false;
    if(phase == START)
    {    
        InternalSetCurrentSpeed(dir,mv->startAccel->bgnSpeed);
        startTime = millis();
        refresh = true;
        phase = ACCELERATION_AND_GO;
    }

    currentTime = millis() - startTime;

    if(phase == ACCELERATION_AND_GO)
    {
        InternalChangeSpeed(mv->startAccel,refresh);

        if(tm != NO_TIME)
            if(currentTime + mv->finishAccel->time_ms >= tm->time_ms)
            {
                refresh = true;
                phase = DECELERATION;
            }
    }
    if(phase == DECELERATION)
    {
        InternalChangeSpeed(mv->finishAccel,refresh);
    }

    if(interrupter > 0)
    {
        Stop();
        if((tm != NO_TIME) && 
           (currentTime < (tm->time_ms - tm->undertime_ms)))
        {
            Error(UNDERMOVE,this);
            return 0;
        }
        else
        {
            finishFlag = true;
            return 1;
        }
    }

    if(tm != NO_TIME)
    {
        if((currentTime >= tm->time_ms) && (interrupter < 0))
        {
            Stop();
            finishFlag = true;
            return 1;
        }
        if(currentTime >= (tm->time_ms + tm->overtime_ms))
        {
            Stop();
            Error(OVERMOVE,this);
            return 0;
        }
    }
    
    return 0;
}

void MyCollectorEngine::SetCurrentSpeed(ce_dir_t dir,uint8_t speed)
{
    manualFlag = true;
    InternalSetCurrentSpeed(dir,speed);
}

void MyCollectorEngine::Stop()
{
    moveFlag = false;
    stopFlag = true;
    if(freeStay)
        digitalWrite(enPin, false);
    else
        digitalWrite(enPin, true);
    if(!externalDirectionControl)
    {
        digitalWrite(firstPin, false);
        digitalWrite(secondPin, false);
    }
}

void MyCollectorEngine::StopAll()
{
    MyCollectorEngine* ptr = currentPtr;

    while(ptr != nullptr)
    {
        ptr->Stop();
        ptr = ptr->ptrOnOther;
    }
}

void MyCollectorEngine::Refresh()
{
    Stop();
    finishFlag = false;
    manualFlag = false;
    stopFlag = false;
}

void MyCollectorEngine::RefreshAll()
{
    MyCollectorEngine* ptr = currentPtr;

    while(ptr != nullptr)
    {
        ptr->Refresh();
        ptr = ptr->ptrOnOther;
    }
}

void MyCollectorEngine::CleanError()
{
    errorCommand = 0;
}

void MyCollectorEngine::CleanStaticError()
{
    staticErrorCommand = 0;
}

void MyCollectorEngine::CleanAllErrors()
{
    MyCollectorEngine* ptr = currentPtr;
    while(ptr != nullptr)
    {
        ptr->CleanError();
        ptr = ptr->ptrOnOther;
    }
    CleanStaticError();
}

uint8_t MyCollectorEngine::GetError()
{
    return errorCommand;
}

bool MyCollectorEngine::GetMove()
{
    return moveFlag;
}

bool MyCollectorEngine::GetFinish()
{
    return finishFlag;
}

bool MyCollectorEngine::GetFinishAll()
{
    MyCollectorEngine* ptr = currentPtr;

    while(ptr != nullptr)
    {
        if(!(ptr->GetFinish()))
            return false;
        ptr = ptr->ptrOnOther;
    }
    return true;
}

uint32_t MyCollectorEngine::GetCurrentTime()
{
    return currentTime;
}

uint8_t MyCollectorEngine::GetCurrentSpeed()
{
    return speed;
}

uint8_t MyCollectorEngine::GetID()
{
    return ID;
}