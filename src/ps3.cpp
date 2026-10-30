#include <Arduino.h>
#include "globals.h"
#ifdef INPUT_PS3
#include "ps3.h"
#include "debug.h"
#include <Ps3Controller.h>

void onPs3Notify()
{
    if (Ps3.event.button_down.down)
        remoteControl.setGains(0.05, 0.3);
    if (Ps3.event.button_down.left)
        remoteControl.setGains(0.1, 0.6);
    if (Ps3.event.button_down.up)
        remoteControl.setGains(0.2, 0.8);
    if (Ps3.event.button_down.right)
        remoteControl.setGains(0.25, 1.0);
        
    if (Ps3.event.button_down.circle)
        remoteControl.setSelfRight(true);
    if (Ps3.event.button_down.cross)
        remoteControl.setDisableControl(true);
        
    if (Ps3.event.button_down.r1)
    {
        if (remoteControl.getSpeedOffset() < 20.0)
            remoteControl.updateSpeedOffset(0.5);
    }
    if (Ps3.event.button_down.r2)
    {
        if (remoteControl.getSpeedOffset() > -20.0)
            remoteControl.updateSpeedOffset(-0.5);
    }
}

void onPs3Connect()
{
    digitalWrite(PIN_LED, 1);
    DB_PRINTLN("Bluetooth controller connected");
}

void onPs3Disconnect()
{
    digitalWrite(PIN_LED, 0);
    DB_PRINTLN("Bluetooth controller disconnected");
    remoteControl.resetState();
}

void Ps3_setup()
{
    // BT MAC
    char BTaddress[20] = "00:00:00:00:00:00";

    // Ps3.begin("24:0a:c4:31:3d:86");
    Ps3.attach(onPs3Notify);
    Ps3.attachOnConnect(onPs3Connect);
    Ps3.attachOnDisconnect(onPs3Disconnect);
    Ps3.begin();
    String address = Ps3.getAddress();
    int bt_len = address.length() + 1;
    address.toCharArray(BTaddress, bt_len);
    DB_PRINT("Bluetooth MAC address: ");
    DB_PRINTLN(address);
}

void Ps3_loop()
{
    if (Ps3.isConnected())
    {
        remoteControlType rcSnap = remoteControl.getSnapshot();
        
        // PS3 input range is -127 ... 127
        float calcSpeed = -1 * Ps3.data.analog.stick.ry / 1.27 * rcSnap.speedGain + rcSnap.speedOffset;
        float calcSteer = Ps3.data.analog.stick.rx / 1.27 * rcSnap.steerGain;
        
        remoteControl.updateDriveInputs(calcSpeed, calcSteer);
        // Other PS3 inputs are read in a separate interrupt function
    }
}

#endif // INPUT_PS3
