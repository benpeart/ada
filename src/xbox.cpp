#include <Arduino.h>
#include "globals.h"
#ifdef INPUT_XBOX
#include "xbox.h"
#include "debug.h"
#include <XboxSeriesXControllerESP32_asukiaaa.hpp>
#include "led.h"

#define SPEED_DEADZONE_RADIUS 0.05
#define STEERING_DEADZONE_RADIUS 0.08

// bind to any xbox controller
XboxSeriesXControllerESP32_asukiaaa::Core xboxController;

void onXboxNotify()
{
    xboxController.getReceiveNotificationAt();
    if (xboxController.xboxNotif.btnDirDown)
        remoteControl.setGains(0.05, 0.3);
    if (xboxController.xboxNotif.btnDirLeft)
        remoteControl.setGains(0.1, 0.6);
    if (xboxController.xboxNotif.btnDirUp)
        remoteControl.setGains(0.2, 0.8);
    if (xboxController.xboxNotif.btnDirRight)
        remoteControl.setGains(0.25, 1.0);
        
    if (xboxController.xboxNotif.btnB)
        remoteControl.setSelfRight(true);
    if (xboxController.xboxNotif.btnA)
        remoteControl.setDisableControl(true);
        
    if (xboxController.xboxNotif.btnRB)
    {
        if (remoteControl.getSpeedOffset() < 0.20)
            remoteControl.updateSpeedOffset(0.005);
    }
    if (xboxController.xboxNotif.btnLB)
    {
        if (remoteControl.getSpeedOffset() > -0.20)
            remoteControl.updateSpeedOffset(-0.005);
    }
}

void onXboxConnect()
{
    LED_set(LED_CONTROLLER_CONNECTED, CRGB::Green);
    DB_PRINTLN("Bluetooth MAC address: " + xboxController.buildDeviceAddressStr());
    DB_PRINT(xboxController.xboxNotif.toString());
    DB_PRINTLN("Xbox controller connected");
}

void onXboxDisconnect()
{
    LED_set(LED_CONTROLLER_CONNECTED, CRGB::Red);
    DB_PRINTLN("Xbox controller disconnected");
    remoteControl.resetState();
}

void Xbox_setup()
{
    LED_set(LED_CONTROLLER_CONNECTED, CRGB::Red);
    xboxController.begin();
}

void Xbox_loop()
{
    static boolean firstNotification = true;
    xboxController.onLoop();
    if (xboxController.isConnected())
    {
        if (xboxController.isWaitingForFirstNotification())
        {
            //        DB_PRINTLN("waiting for first notification");
        }
        else
        {
            if (firstNotification)
            {
                firstNotification = false;
                onXboxConnect();
            }
            
            remoteControlType rcSnap = remoteControl.getSnapshot();

            // normalize the controller input to the range of 0.0 to 1.0
            float car_speed_forward = ((float)xboxController.xboxNotif.trigRT / XboxControllerNotificationParser::maxTrig);
            float car_speed_reverse = ((float)xboxController.xboxNotif.trigLT / XboxControllerNotificationParser::maxTrig);

            // subtract the requested reverse speed from the requested forward speed in case both triggers are requesting different values
            float calcSpeed = -(car_speed_forward - car_speed_reverse);

            // if within the dead zone, zero it out
            if (calcSpeed > -SPEED_DEADZONE_RADIUS && calcSpeed < SPEED_DEADZONE_RADIUS)
                calcSpeed = 0;

            // normalize the controller input to the range of -1.0 to 1.0
            float calcSteer = (float)(xboxController.xboxNotif.joyLHori - (XboxControllerNotificationParser::maxJoy / 2)) / (XboxControllerNotificationParser::maxJoy / 2);

            // if within the dead zone, zero it out
            if (calcSteer > -STEERING_DEADZONE_RADIUS && calcSteer < STEERING_DEADZONE_RADIUS)
                calcSteer = 0;

            // use a power of 2 (squared) response curve to dampen the response around center and ramp it up the further you go
            if (calcSteer < 0)
                calcSteer = -(calcSteer * calcSteer);
            else
                calcSteer = calcSteer * calcSteer;
            DB_PRINTF("calcSteer = %f\r", calcSteer);

            // adjust the gain and scale the result according to the d-pad input
            calcSpeed = calcSpeed * rcSnap.speedGain + rcSnap.speedOffset;
            calcSteer = calcSteer * rcSnap.steerGain;

            // now scale the output from -1.0 to 1.0 to -100 to 100
            calcSpeed *= 100;
            calcSteer *= 100;
            
            remoteControl.updateDriveInputs(calcSpeed, calcSteer);

            // handle other Xbox inputs
            onXboxNotify();
        }
    }
    else
    {
        if (!firstNotification)
            onXboxDisconnect();
        firstNotification = true;
    }
}
#endif // INPUT_XBOX
