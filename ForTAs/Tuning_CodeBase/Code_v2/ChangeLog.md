
---
Update 5-Dec-2026 12:36pm
=
    by Subhadeep Paul (spaul99)
    commit: Updated version 2 - bias first LPF next
    
- Change the sequence
    - first do bias correction
    - Then low pass filter (LPF)
    - the bias correction in acc is still not working
---
Update: 5-Dec-2026 2:30am
=

    by Subhadeep Paul (spaul99)
    commit: added tuning code base version 2
    Working code with sparkbee circuit diagram



 *** NOTE: Code is fully working in my system and bot. Your bot might need a different set of PID parameters.

 - Changed the code structure : helper function -> setup function -> loop function

 - added integral Anti-windup design and removed the saturating integral term

 - Changed bias calculation to get bias for ax, gy, and az in place of gx, gy, gz. 
    Reason: we are not using gx & gz so no point calculating those. 
    Although, bias correction for ax, az are not applied in this version as that brings some unstability which needs to be resolved first before release.

 - Removed unnecessary codes/variables: Removed related codes for ay, gx, and gz so reduce unnecessary complexity

 - Refined DEBUG part to print necessary parameters only

 - Renamed a lot of variable names so that the parameters and variables are understandable by just looking at the name (atleast I think that way for now, some might still be named terribly)
      example of renames: pwm -> control_input_pwm, setpoint -> ref_angle, angle -> tilt_angle, ... many more. check !!!

 - Added correction factor (MotorA_cf & MotorB_cf) for motor speed. In case of both motor having differance in speed change those parameters.

 - Callibration follows the previous EEPROM saving method: in CALIBRATION MODE the bias data will get saved in the EEPROM and in RUNNING MODE it will load the bias data from EEPROM

 - built-in LED is used as indicator so we can debug without serial monitor. Check each point of error or successcode. there is a way to view it in built-in LED.

---
