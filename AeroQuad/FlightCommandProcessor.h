/*
  AeroQuad v3.0.1 - February 2012
 www.AeroQuad.com
 Copyright (c) 2012 Ted Carancho.  All rights reserved.
 An Open Source Arduino based multicopter.
 
 This program is free software: you can redistribute it and/or modify 
 it under the terms of the GNU General Public License as published by 
 the Free Software Foundation, either version 3 of the License, or 
 (at your option) any later version. 
 
 This program is distributed in the hope that it will be useful, 
 but WITHOUT ANY WARRANTY; without even the implied warranty of 
 MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the 
 GNU General Public License for more details. 
 
 You should have received a copy of the GNU General Public License 
 along with this program. If not, see <http://www.gnu.org/licenses/>. 
 */

// FlightCommandProcessor is responsible for decoding transmitter stick combinations
// for setting up AeroQuad modes such as motor arming and disarming

#ifndef _AQ_FLIGHT_COMMAND_READER_
#define _AQ_FLIGHT_COMMAND_READER_



#if defined(AltitudeHoldBaro) || defined(AltitudeHoldRangeFinder)
boolean isPositionHoldEnabledByUser() {
#if defined(UseGPSNavigator)
  if ((receiverCommand[AUX1] < 1750) || (receiverCommand[AUX2] < 1750)) {
    return true;
  }
  return false;
#else
  if (receiverCommand[AUX1] < 1750) {
    return true;
  }
  return false;
#endif
}
#endif

#if defined AltitudeHoldBaro || defined AltitudeHoldRangeFinder
void processAltitudeHoldStateFromReceiverCommand() {
  if (isPositionHoldEnabledByUser()) {
    if (altitudeHoldState != ALTPANIC) {  // check for special condition with manditory override of Altitude hold
      if (!isAltitudeHoldInitialized) {
#if defined AltitudeHoldBaro
        baroAltitudeToHoldTarget = getBaroAltitude();
        PID[BARO_ALTITUDE_HOLD_PID_IDX].integratedError = 0;
        PID[BARO_ALTITUDE_HOLD_PID_IDX].lastError = baroAltitudeToHoldTarget;
#endif
#if defined AltitudeHoldRangeFinder
        sonarAltitudeToHoldTarget = rangeFinderRange[ALTITUDE_RANGE_FINDER_INDEX];
        PID[SONAR_ALTITUDE_HOLD_PID_IDX].integratedError = 0;
        PID[SONAR_ALTITUDE_HOLD_PID_IDX].lastError = sonarAltitudeToHoldTarget;
#endif
        altitudeHoldThrottle = receiverCommand[THROTTLE];
        isAltitudeHoldInitialized = true;
      }
      altitudeHoldState = ON;
    }
  } else {
    isAltitudeHoldInitialized = false;
    altitudeHoldState = OFF;
  }
}
#endif


#if defined(AutoLanding)
void processAutoLandingStateFromReceiverCommand() {
  if (receiverCommand[AUX3] < 1750) {
    if (altitudeHoldState != ALTPANIC) {  // check for special condition with manditory override of Altitude hold
      if (isAutoLandingInitialized) {
        autoLandingState = BARO_AUTO_DESCENT_STATE;
#if defined AltitudeHoldBaro
        baroAltitudeToHoldTarget = getBaroAltitude();
        PID[BARO_ALTITUDE_HOLD_PID_IDX].integratedError = 0;
        PID[BARO_ALTITUDE_HOLD_PID_IDX].lastError = baroAltitudeToHoldTarget;
#endif
#if defined AltitudeHoldRangeFinder
        sonarAltitudeToHoldTarget = rangeFinderRange[ALTITUDE_RANGE_FINDER_INDEX];
        PID[SONAR_ALTITUDE_HOLD_PID_IDX].integratedError = 0;
        PID[SONAR_ALTITUDE_HOLD_PID_IDX].lastError = sonarAltitudeToHoldTarget;
#endif
        altitudeHoldThrottle = receiverCommand[THROTTLE];
        isAutoLandingInitialized = true;
      }
      altitudeHoldState = ON;
    }
  } else {
    autoLandingState = OFF;
    autoLandingThrottleCorrection = 0;
    isAutoLandingInitialized = false;
#if defined(UseGPSNavigator)
    if ((receiverCommand[AUX1] > 1750) && (receiverCommand[AUX2] > 1750)) {
      altitudeHoldState = OFF;
      isAltitudeHoldInitialized = false;
    }
#else
    if (receiverCommand[AUX1] > 1750) {
      altitudeHoldState = OFF;
      isAltitudeHoldInitialized = false;
    }
#endif
  }
}
#endif


#if defined(UseGPSNavigator)
void processGpsNavigationStateFromReceiverCommand() {
  // Init home command
  if (motorArmed == OFF && receiverCommand[THROTTLE] < MINCHECK && receiverCommand[ZAXIS] < MINCHECK && receiverCommand[YAXIS] > MAXCHECK && receiverCommand[XAXIS] > MAXCHECK && haveAGpsLock()) {

    homePosition.latitude = currentPosition.latitude;
    homePosition.longitude = currentPosition.longitude;
    homePosition.altitude = DEFAULT_HOME_ALTITUDE;
  }


  if (receiverCommand[AUX2] < 1750) {  // Enter in execute mission state, if none, go back home, override the position hold
    if (!isGpsNavigationInitialized) {
      gpsRollAxisCorrection = 0;
      gpsPitchAxisCorrection = 0;
      gpsYawAxisCorrection = 0;
      isGpsNavigationInitialized = true;
    }

    positionHoldState = OFF;  // disable the position hold while navigating
    isPositionHoldInitialized = false;

    navigationState = ON;
  } else if (receiverCommand[AUX1] < 1250) {  // Enter in position hold state
    if (!isPositionHoldInitialized) {
      gpsRollAxisCorrection = 0;
      gpsPitchAxisCorrection = 0;
      gpsYawAxisCorrection = 0;

      positionHoldPointToReach.latitude = currentPosition.latitude;
      positionHoldPointToReach.longitude = currentPosition.longitude;
      positionHoldPointToReach.altitude = getBaroAltitude();
      isPositionHoldInitialized = true;
    }

    isGpsNavigationInitialized = false;  // disable navigation
    navigationState = OFF;

    positionHoldState = ON;
  } else {
    // Navigation and position hold are disabled
    positionHoldState = OFF;
    isPositionHoldInitialized = false;

    navigationState = OFF;
    isGpsNavigationInitialized = false;

    gpsRollAxisCorrection = 0;
    gpsPitchAxisCorrection = 0;
    gpsYawAxisCorrection = 0;
  }
}
#endif


byte beepsRemaining = 0;
unsigned long lastBeepStepTime = 0;

void beepMotors(byte count) {
  // Only start a new sequence if idle and 2s have passed since the last beep
  if (beepsRemaining == 0 && (millis() - lastBeepStepTime >= 2000)) {
    beepsRemaining = count;
  }
}

void checkForMotorBeeps() {
  if (motorArmed == ON) { // Do not beep if armed
    beepsRemaining = 0;
    return;
  }

  // Wait 250ms between chirps
  if (beepsRemaining > 0 && (millis() - lastBeepStepTime >= 250)) {
    pulseMotors(1); // Pulses 1080us -> delay(50) -> immediately returns to MINCOMMAND
    beepsRemaining--;
    lastBeepStepTime = millis(); // Starts the cooldown automatically after the last beep
  }
}

// If we leave the throttle too low for too long while armed, enter failsafe mode
bool isFailsafeTriggered() {
  static unsigned long failsafeStartTime = 0;
  // Count whenever armed AND throttle is below 1130us (covers 1000us idle and 1090us failsafe)
  if (motorArmed == ON && receiverCommand[THROTTLE] < 1130) {
    if (failsafeStartTime == 0) {
      failsafeStartTime = millis();
    } else if (millis() - failsafeStartTime >= 10000) {  // 10 seconds
      failsafeTriggered = true;
      failsafeStartTime = 0;
      return true;
    }
  } else {
    failsafeStartTime = 0;
  }
  return false;
}

// Check for 5 pulses of the "AUX1" channel to indicate we want to calibrate accel/gyro
// If there are not enough pulses within 10s then we reset
void checkForGyroscopeCalibration() {
  static unsigned long calibrationStartTimer = 0;
  static unsigned int pulseCount = 0;
  static bool onHighPulse = false;
  static bool wasHigh = false;
  static bool wasLow = false;

  if (motorArmed == OFF && receiverCommand[THROTTLE] < 1130) {
    // Pulse counters
    if (receiverCommand[AUX1] > 1700) {
      wasHigh = true;
      if(onHighPulse && calibrationStartTimer != 0) {
        pulseCount++;
        onHighPulse = false;
      }
    } else if (receiverCommand[AUX1] < 1300) {
      wasLow = true;
      if (!onHighPulse && calibrationStartTimer != 0) {
        pulseCount++;
        onHighPulse = true;
      }
    }

    // Start checking if we should calibrate because there was a recent flip
    if (calibrationStartTimer == 0 && wasLow && wasHigh) {
      calibrationStartTimer = millis();
      wasLow = false;
      wasHigh = false;
    }

    // Timeout check need to receive pulses within 10s
    if(calibrationStartTimer != 0) {
      if (millis() - calibrationStartTimer >= 10000) {
        // 10s passed, reset calibration check
        pulseCount = 0;
        onHighPulse = false;
        calibrationStartTimer = 0;
        wasLow = false;
        wasHigh = false;
      } else { // Under 10s
        if (pulseCount > 5) {
          calibrateGyro();
          computeAccelBias();
          storeSensorsZeroToEEPROM();
          calibrateKinematics();
          zeroIntegralError();
          pulseMotors(3);

          // Reset calibration check
          pulseCount = 0;
          onHighPulse = false;
          calibrationStartTimer = 0;
          wasLow = false;
          wasHigh = false;
        }
      }
    }
    
  } else { // Motor is either armed or the throttle is too high, don't check for calibration commands
    calibrationStartTimer = 0;
    pulseCount = 0;
    onHighPulse = false;
    wasLow = false;
    wasHigh = false;
  }
}


void checkDisarmQuad() {
  if ((isFailsafeTriggered() || receiverCommand[MODE] < 1700) && (motorArmed == ON || inFlight)) {
    commandAllMotors(MINCOMMAND);
    motorArmed = OFF;
    safetyCheck = OFF;
    inFlight = false;
  }
}

/**
 * This function is only run if the throttle is zero'd (probably still good to check anyways though)
 * Arms motors, checks gyros, and ensures transmitter channels are in a good range
 * Will beep 6 times if failsafe has been triggered and arming was attempted
 */
void processZeroThrottleFunctionFromReceiverCommand() {
  // Calibrate gyro if there are a certain number up and down pulses on channel 6 "AUX1"
  checkForGyroscopeCalibration();

  // Arm motors (channel 5 > 1700)
  if (receiverCommand[MODE] > 1700 && receiverCommand[THROTTLE] < MINCHECK && motorArmed == OFF && safetyCheck == ON) {
    if (failsafeTriggered) { // do not re-arm if the failsafe has been triggered
      beepMotors(6);
    } else {
      // Actually turn on the motors
      for (byte motor = 0; motor < LASTMOTOR; motor++) {
          motorCommand[motor] = MINTHROTTLE;
      }
      motorArmed = ON;
    }
    zeroIntegralError();
  }

  // Prevents accidental arming of motor output if transmitter channels are not within range + throttle
   if (receiverCommand[XAXIS] > MINCHECK && receiverCommand[XAXIS] < MAXCHECK &&
      receiverCommand[YAXIS] > MINCHECK && receiverCommand[YAXIS] < MAXCHECK &&
      receiverCommand[ZAXIS] > MINCHECK && receiverCommand[ZAXIS] < MAXCHECK &&
      receiverCommand[THROTTLE] > 900 && receiverCommand[THROTTLE] < MINCHECK && 
      safetyCheck == OFF) { // extra check just in case a channel goes out of range we don't want to beep mid air
    safetyCheck = ON;
  } else if (safetyCheck == OFF) {
    beepMotors(3); // safety check not passed
  }
}


/**
 * readPilotCommands
 * 
 * This function is responsible to read receiver
 * and process command from the users
 */
void readPilotCommands() {
  readReceiver();
  checkForMotorBeeps(); // util func to let beeps be non-blocking
  checkDisarmQuad(); // failsafe checker, disarm motors if channel 5 < 1300 or throttle is minimum + armed for 10s

  if (receiverCommand[THROTTLE] < MINCHECK) { // throttle is low enough, do stuff
    processZeroThrottleFunctionFromReceiverCommand();
  }

  // Motors Armed, start flying
  if (!inFlight) {
    if (motorArmed == ON && receiverCommand[THROTTLE] > minArmedThrottle) {
      inFlight = true;
    }
  }

  // Check Mode switch for Acro or Stable
  if (receiverCommand[AUX1] > 1500) {
    flightMode = ATTITUDE_FLIGHT_MODE;
  } else {
    flightMode = RATE_FLIGHT_MODE;
  }

  // Reset balancing code when changing flight modes
  if (previousFlightMode != flightMode) {
    zeroIntegralError();
    previousFlightMode = flightMode;
  }
}

#endif  // _AQ_FLIGHT_COMMAND_READER_
