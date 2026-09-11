
   * page with some notes about ddPrint on an Ender5 (pro): ibrieger.de/ddprint-ender-5.html
   * page with some notes about ddPrint on a Anycubic I3 Mega (S): http://ibrieger.de/ddprint-anycubic-i3.html
   * sensor housing stl's files: (http://github.com/ErwinRieger/ddprint/tree/master/stl).
   * simple install script (ddinstall.sh) and a script for firmware flashing (dd-fw-upload.sh).
   * ProtoThreads library (github.com/benhoyt/protothreads-cpp.git) 
   
   + ddprint uses Python3 

   + Ported ddPrint to Anycubic I3M printer:
   * Auto-baudrate: added new printer profile setting 'baudRateLimit' for the Anycubic i3m (it does not work with 1 Mbaud baudrate).
     Switch between 1000000, 500000 and 250000 baud.
   * initial baudrate to 500 kbaud, 1 Mbaud is to fast for Anycubic i3m.

   * Environment: env. var $DDPRINTDEV.
   * Firmware build: ARDUINO_PORT is computed from DDPRINTDEV environment var.
   * command "continuosmove" for testing, allow simple movements of the printer (without homing) for debugging/initial setup.  Note: no acceleration and no endstop-check - dangerous.

   * plot_mat_profile.py scipt: display of material profiles.

   + One of the main features of ddprint: using a flowratesensor 
   * Feature: automatic material profile measurement, determine *into-air* and *printing* volumetric flowrate data.
   * Feature: material profiles
   * feature: auto-temp
   * Feature: temperatuer-limiter.
   * Feature: flowrate-limiter.
   * Feature: ddprint uses Integer math instead of floating point because of the weak atmega cpu

   asciinema screencast for the following ddPrint commands:
   * ddprint getstatus (shortform: ddprint stat)
   * ddprint top
   * ddprint mon

   * Ender5 users a Creality melzi board (atmega1284p based).
   * script *thermistor_table.py* to generate thermistor tables (c-code).

   * some images here: github.com/ErwinRieger/ddprint/blob/master/images


   Experimental (unused and not working) features:
   * Added a experimental reprap usbserial interface using a pseudo-tty to use OctoPrint 
     as a frontend for ddPrint. Not much functionality yet: display temperatures and some
     SD card commands (stubs).
   * Host, Experimental: added *reconnect* command.
       To reconnect to a running printer, works after
       download is complete, but not if disconnected
       while downloading stepper data.



