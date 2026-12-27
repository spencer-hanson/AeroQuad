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

bool blockArming = true;
// if there is an error, this becomes false and requires ch5 to go < 1700 to become true again
// cannot arm without this being true
bool armingIsFresh = false; 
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

bool throttleCheck() {
  return receiverCommand[THROTTLE] < MINCHECK;
}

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

// check if the channels are in the accepted range (1000-2000 ish)
bool channelsInRange() {
  return receiverCommand[XAXIS] > MINCHECK && receiverCommand[XAXIS] < MAXCHECK &&
    receiverCommand[YAXIS] > MINCHECK && receiverCommand[YAXIS] < MAXCHECK &&
    receiverCommand[ZAXIS] > MINCHECK && receiverCommand[ZAXIS] < MAXCHECK &&
    receiverCommand[THROTTLE] > 900 && receiverCommand[THROTTLE] < MAXCHECK;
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

  if (motorArmed == OFF && throttleCheck()) {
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

void disarm() {
    motorArmed = OFF;
    safetyCheck = OFF;
    inFlight = false;
    armingIsFresh = false;
    blockArming = true;
}

void arm() {
  // Actually turn on the motors
  for (byte motor = 0; motor < LASTMOTOR; motor++) {
    motorCommand[motor] = MINTHROTTLE;
  }
  motorArmed = ON;
  zeroIntegralError();
}

void checkDisarmQuad() {
  // if channel 5 drops below 1700 and we're armed or in flight, disarm
  if (isFailsafeTriggered() || (receiverCommand[MODE] < 1700 && (motorArmed == ON || inFlight))) {
    commandAllMotors(MINCOMMAND);
    disarm();
  }
}

bool armingChannelHigh() {
  return receiverCommand[MODE] > 1700;
}

bool canArmMotorsNoThrottleCheck() {
  return armingChannelHigh() && motorArmed == OFF && safetyCheck == ON && !inFlight
  && !failsafeTriggered && armingIsFresh && !blockArming;
}


bool processArmingBlockers() {
  // true - can continue, false - fatal, quit loop
  if (motorArmed == OFF) {
    // Prevents accidental arming of motor output if transmitter channels are not within range + throttle not maxed
    if (!channelsInRange()) {
        disarm();
        beepMotors(2); // safety check not passed
        return false; // there is an issue with channels, cannot continue
    }

    // Throttle must be low
    if (!throttleCheck()) {
      blockArming = true;
      armingIsFresh = false;
    }

    // we want to arm but there was a recoverable error 
    if (armingChannelHigh() && !armingIsFresh) {
      beepMotors(1); // need to disarm and re-arm
      return true;
    }

    blockArming = false;
  }
  // if we're in flight or the motors are on, don't check
  return true;
}


// Function to handle dropping of channels
unsigned long axisDisconnectTimer[3] = {0, 0, 0};

void sanitizeAxisChannel(byte ch) {
  if (receiverCommand[ch] < 900 || receiverCommand[ch] > 2100) {  // dont panic yet
    if (axisDisconnectTimer[ch] == 0) {
      axisDisconnectTimer[ch] = millis();
    }

    if (millis() - axisDisconnectTimer[ch] >= 50) { // ok panic after 50ms of no reconnect and level out
      receiverCommand[ch] = 1500;
    } else {
      receiverCommand[ch] = constrain(receiverCommand[ch], 1000, 2000); // Clamp brief <50ms blips
    }
  } else {
    axisDisconnectTimer[ch] = 0;
    receiverCommand[ch] = constrain(receiverCommand[ch], 1000, 2000);
  }
}

unsigned long thrDisconnectTimer = 0;
int lastValidThrottle = 1000;
int failsafeThrottleTarget = 1000;
bool throttleFailsafeActive = false;
// if our channels disconnect or drop we want to smooth that out
// by either ramping down throttle, or leveling out pitch/yaw/roll and hoping it reconnects
void sanitizeAndFailsafeChannels() {
  // 1. Process Roll, Pitch, and Yaw independently
  sanitizeAxisChannel(XAXIS);
  sanitizeAxisChannel(YAXIS);
  sanitizeAxisChannel(ZAXIS);

  // 2. Process Throttle: Hold last good value for 100ms, then ramp down to 1090us
  if (receiverCommand[THROTTLE] < 900 || receiverCommand[THROTTLE] > 2100) {
    if (thrDisconnectTimer == 0) {
      thrDisconnectTimer = millis();
      failsafeThrottleTarget = lastValidThrottle;
    }

    if (millis() - thrDisconnectTimer >= 100) { // after 100ms of no valid throttle we start the failsafe
      throttleFailsafeActive = true;
      if (failsafeThrottleTarget > 1090) {
        failsafeThrottleTarget -= 2; // ~100us/sec descent rate at 50Hz
      }
      receiverCommand[THROTTLE] = failsafeThrottleTarget;
    } else {
      receiverCommand[THROTTLE] = lastValidThrottle; // the first 100ms we keep the throttle the same for blips
    }
  } else { // throttle is fine
    thrDisconnectTimer = 0;
    throttleFailsafeActive = false;
    receiverCommand[THROTTLE] = constrain(receiverCommand[THROTTLE], 1000, 2000);
    lastValidThrottle = receiverCommand[THROTTLE];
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
  // Disarm should ALWAYS be the second thing run behind the readReceiver()
  checkDisarmQuad(); // Check to see if we should turn off the quad
  // do not re-arm if the failsafe has been triggered
  if (failsafeTriggered) { 
      disarm();
      beepMotors(6);
      checkForMotorBeeps();
      return;
  }
  // failsafe checks end
  checkForMotorBeeps(); // util func to let beeps be less/non-blocking

  // Pre pre-arming checks (lol)
  if(!processArmingBlockers()) { return; }

  // Calibrate gyro if there are a certain number up and down pulses on channel 6 "AUX1"
  // and motors not armed
  checkForGyroscopeCalibration();
  // clamp and center yaw/pitch/roll, ramps throttle down if the channel disconnects
  sanitizeAndFailsafeChannels();

  if (!blockArming) { // Should we arm
      safetyCheck = ON; // built-in safety check is just a throttle check lol
      // Arm motors (channel 5 > 1700)
      if (canArmMotorsNoThrottleCheck()) { arm(); }
  }

  // Motors Armed, start flying
  if (!inFlight) {
    if (motorArmed == ON && receiverCommand[THROTTLE] > minArmedThrottle) {
      inFlight = true;
    }
  }

  // Refresh arming switch
  if (receiverCommand[MODE] < 1300) {
    armingIsFresh = true;
  }

   // Check if any primary channel is currently in a disconnect/failsafe state
  bool anyChannelDisconnected = (axisDisconnectTimer[XAXIS] != 0) ||
                                (axisDisconnectTimer[YAXIS] != 0) ||
                                (axisDisconnectTimer[ZAXIS] != 0) ||
                                throttleFailsafeActive;

  // Force level mode during any channel disconnect; otherwise follow AUX1 switch
  if (anyChannelDisconnected || receiverCommand[AUX1] > 1500) {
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
