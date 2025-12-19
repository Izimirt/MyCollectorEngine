#include "MyCollectorEngine.h"

MyCollectorEngine* MyCollectorEngine::currentPtr = nullptr;

MyCollectorEngine* MyCollectorEngine::unitPtr = nullptr;

bool MyCollectorEngine::stopFlag = false;

uint8_t MyCollectorEngine::numEngines = 0;

MyCollectorEngine::MyCollectorEngine(uint16_t firstPin, uint16_t secondPin, uint16_t enPin, bool freeStay, void (*Error)(void*))
{
    SetEngine(firstPin,secondPin,enPin,freeStay,Error);
}

MyCollectorEngine::MyCollectorEngine(uint16_t enPin, bool freeStay, void (*Error)(void*)) : MyCollectorEngine()
{
    SetEngine(enPin,freeStay,Error);
}

MyCollectorEngine::MyCollectorEngine()
{
    ptrOnOther = currentPtr;
    currentPtr = this;
    numEngines++;
    ID = numEngines;
}

void MyCollectorEngine::SetEngine(uint16_t firstPin, uint16_t secondPin, uint16_t enPin, bool freeStay, void (*Error)(void*))
{
    this->firstPin = firstPin;
    this->secondPin = secondPin;
    this->enPin = enPin;
    this->freeStay = freeStay;
    this->Error = Error;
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

void MyCollectorEngine::SetEngine(uint16_t enPin, bool freeStay, void (*Error)(void*))
{
    this->enPin = enPin;
    this->freeStay = freeStay;
    this->Error = Error;
    externalDirectionControl = true;
    pinMode(enPin, OUTPUT);
    if(freeStay)
        digitalWrite(enPin, false);
    else
        digitalWrite(enPin, true);
}

void MyCollectorEngine::SetMove(uint16_t minSpeed, uint16_t maxSpeed, uint16_t accelerationTimeMsec, uint32_t timeMsec, uint16_t undertimeMsec, uint16_t overtimeMsec, uint8_t setNumber)
{
    Set[setNumber].minSpeed = constrain(minSpeed,0,255);
    Set[setNumber].maxSpeed = constrain(maxSpeed,0,255);
    Set[setNumber].millisStep = (accelerationTimeMsec / (float)(maxSpeed - minSpeed));
    if(Set[setNumber].millisStep < 1)
        Set[setNumber].millisStep = 1;
    if(undertimeMsec == 0)
        undertimeMsec = timeMsec;
    Set[setNumber].timeMsec = timeMsec;
    Set[setNumber].accelerationTimeMsec = constrain(accelerationTimeMsec,0,timeMsec/2);
    Set[setNumber].undertimeMsec = undertimeMsec;
    Set[setNumber].overtimeMsec = overtimeMsec;
}

bool MyCollectorEngine::Move(bool direction, int8_t setNumber, int8_t interrupter)
{
    if(manualFlag)
        return 0;

    if(stopFlag)
        return 0;

    if(errorCommand)
        return 0;

    if(finishFlag)
        return 1;

    if(!moveFlag)
    {
        moveFlag = true;
        if(!externalDirectionControl)
        {
            if(direction)
                digitalWrite(firstPin, true);
            else
                digitalWrite(secondPin, true);
        }
        speed = Set[setNumber].minSpeed;
        start_time = millis();
        currentTime = 0;
    }

    if(interrupter > 0)
    {
        Stop();
        if((Set[setNumber].timeMsec != 0) &&
           (currentTime < (Set[setNumber].timeMsec - Set[setNumber].undertimeMsec)))
        {
            errorCommand = SetError(UNDER);
            if(Error != nullptr)
                Error(this);
            return 0;
        }
        finishFlag = true;
        return 1;
    }

    if((currentTime >= Set[setNumber].timeMsec) &&
       (Set[setNumber].timeMsec != 0) &&
       (interrupter < 0))
    {
        Stop();
        finishFlag = true;
        return 1;
    }

    if((currentTime >= (Set[setNumber].timeMsec + Set[setNumber].overtimeMsec)) &&
       (Set[setNumber].timeMsec != 0))
    {
        Stop();
        errorCommand = SetError(OVER);
        if(Error != nullptr)
            Error(this);
        return 0;
    }

    if(millis() >= previous_millis + Set[setNumber].millisStep)
    {
        if((speed < Set[setNumber].maxSpeed) &&
           (currentTime < Set[setNumber].timeMsec / 2 || Set[setNumber].timeMsec == 0))
        {
            speed++;
            analogWrite(enPin,speed);
        }
        else if((speed > Set[setNumber].minSpeed) &&
                (currentTime > Set[setNumber].timeMsec - Set[setNumber].accelerationTimeMsec) &&
                (Set[setNumber].timeMsec != 0))
        {
            speed--;
            analogWrite(enPin,speed);
        }

        previous_millis = millis();  
    }

    if(previous_millis > millis())
        previous_millis = millis();

    currentTime = millis() - start_time;

    return 0;
}

void MyCollectorEngine::ManualMove(bool direction, uint8_t speed)
{
    manualFlag = true;
    if(!externalDirectionControl)
    {
        if(direction)
            digitalWrite(firstPin, true);
        else
            digitalWrite(secondPin, true);
    }
    analogWrite(enPin,speed);
}

void MyCollectorEngine::Stop()
{
    moveFlag = false;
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
    stopFlag = true;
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

uint16_t MyCollectorEngine::GetSpeed()
{
    return speed;
}

uint8_t MyCollectorEngine::GetID()
{
    return ID;
}

uint8_t MyCollectorEngine::SetError(err_t error)
{
    uint8_t result = (uint8_t)error;
    return (result |= ID << 3); 
}
