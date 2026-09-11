
dokumentation:

    Measure2: falls druck nicht "konvergiert", d.h. falls "break on temp" auftritt:
    modell mit mehr flowrate nehmen. Ggf. ist auch feeder zu stark (ender5), in diesem
    fall muss *mingrip* erhöht werden (93%).

---------------------------------------------------------------------------------------

Kurzbeschreibung

ddprint: a fdm 3d printer firmware and printing system

For ultimaker/ramps/atmega265 based printers with a bowden style feeder.

Key features:
-------------

* Uses a incremental sensor to measure extruder flowrate at realtime
  to "close the loop for E". This limits the speed of the printer
  if feeder tends to slip.
* Automatic measurement of feeder system caracteristics for calibration.
* Automatic measurement of filament caracteristics to create filament profiles .
* "Auto temperature algorithm": hotend temperature depends on the
  gcode-requested flowrate. 
* "Temperature-flowrate limiter": speed of printer is limited if hotend
  has not (yet) the right temperature for the requested flowrate.
* Asymmetric PID gains (hotend is heating faster than it's cooling)


https://youtu.be/1Kbl9AZd10Y
https://github.com/ErwinRieger/ddprint
http://ibrieger.de/close_the_loop_for_e.html

---------------------------------------------------------------------------------------

3-er gespann video aufnehmen mit "obs" obs-studio
    Größen fenster:
        * Console: 158x28 chars -> ergibt 1278x503 pixel
        * Hauptfenster: vga 640x480
        * Feeder: 320x240

Ablauf:
    * Beachten: leise sein, helligkeitsschwankungen vermeiden
    * ggf. autofokus ausschalten: a4:/home/ddprint/autofocus.sh
    * Console fenster fordergrund
    * Video starten
    * Print starten, warten bis print startet
    * Console background
    * warten bis fertig
    * Console fordergrund
    * Ui beenden
    * video stop

Video demo modelle:
    * benchy
    * feeder holder
    # feeder: v4-lh02.gcode: versehentlich 1mm (5 layer) bottom und 1.6mm (8) top layer, 0.8er düse

Sonstiges: Video kameras sind Microsoft LifeCam HD-6000 (hauptkamera, die mit autofokus)
und Ms LifeCam HD-3000.

---------------------------------------------------------------------------------------

Todo doc:

   * abschnitt über userinterfaces, bild von ddprintui
   * link to showroom

Todo:

    * fft.py und testFeederUniformity_dataset.py ggf. ins git aufnehmen und beschreiben
    * Möglicher eintrag in reprap wiki: *FlowrateSensor*, auch *extrusion rate sensor* or
      *volumetric speed sensor*, daneben eine art *pressure sensor*.
    * 3d models upload (stl + überarbeiteter source):
      + FRS
    * Möglicher eintrag in awesomeopensource.com
    * FRS bkanntmachen auf reddit/functional3d und facebook/funktional3d
    * makita-adapter (xcat) und weitere sachen bekanntmachen auf reddit/functional3d und facebook/funktional3d
    * videos (mit audio) über temp-limiter (ansteigende geschwindigkeit) und flowrate limiter (first layer)

Todo ddprint:
   * implement "temperature monitoring" to try to detect fault conditions of heaters/machine.
   * ddtool: works with S3D only?

Wertschätzung, buy-me-a-coffee
-------------------------------

   flattr: 10% (5+5) gebühren
   patreon:
   steady: deutscher dienst, mit mehrwertsteuer, 10% + transaktionen
   Tipee: 8% + transaktionen
   PayPal Button, paypal.me:  2% gebühr + 40cent
   buymeacoffee: 5% + transaktione

   Weitere:

      OpenCollective , LaterPay,Comradery 

   Was kann ich anbieten:
      * videos (commandline interface, asciinema)
      * die weiterführung von ddprint:
         + weitere verbesserungen
         + dokumentation
         + weitere unterstützte drucker
         + oktoprint interface
      * unterstützung beim einsatz von ddprint
      * nützliche give-away's, z.b. die kinder-ahk
         + jerg: ich erstelle kleine robots, jerg verschenkt sie mit hinweis auf supportme.
         + zweistufig möglich, kostenlose version in pla, bessere version in petg gegen aufpreis.


   Sonstige anmerkungen:
      * bio-filament, recycling
      * muster anfragen (ggf. gegen aufpreis)

Berechnung kosten 3ddruck:
   * material (inclusive verluste)
   * maschinen stunde: 10E
   * optional: zusätzlich: coating (verbrauchsmaterial handschuhe, becher, pinsel usw.), cleanup
   * Verbrauchsmaterial: alkohol, kleber

---------------------------------------------------------------------------------------

####################################################################################################

Uload locations for project log:

* Github readme log
* Hackaday IO project log
  use "rst2html.py --stylesheet="" /tmp/log.rst" to convert to html and insert as html (html between the closing
  <div> tags in rst2html output).
* Kofi project log
* Facebook

Uload locations for functional facebook/functionalprints, reddit/functionalprints

####################################################################################################

Release log, todo, upload:

####################################################################################################

####################################################################################################

Release log, upload done:

**Wed Jan 26 18:38:29 CET 2022**

* Github: merged *next* branch into *master*.
* Setup page with some notes about ddPrint on a Anycubic I3 Mega (S): http://ibrieger.de/ddprint-anycubic-i3.html
* Uploaded new sensor housing stl's, reworked stl naming scheme (https://github.com/ErwinRieger/ddprint/tree/master/stl).
* Added simple install script (ddinstall.sh) and a script for firmware flashing (dd-fw-upload.sh).
* Added firmware blobs (firmware/build\*/\*.hex)
* Include ProtoThreads library (github.com/benhoyt/protothreads-cpp.git) into ddPrint repository for easier firmware build.


####################################################################################################

Github update: Python3 port and ddPrint on Anycubic I3M

**Mon Jan 17 17:45:47 CET 2022**

Committed the following changes into the *next* branch on github:

+ Python3 port of ddPrint:
    * Converting python files with 2to3 script.
    * Fix integer divisions.
    * Use bytes() and bytearray() instead of strings for binary
      data.
    * Converted scripts and 'ddtool' utility to use python3.

+ Ported ddPrint to Anycubic I3M printer:
    * Pin changes for anycubic i3m.
    * Add support for ATC Semitec 104GT thermocouple.
    * Rework temperature measurement: allow
      different thermocouple types for heated bed
      and hotend.
    * Homing: add support for additional Z1 stepper motor and endstop.
    * Homing: implement dual-z homing.
    * Adjust getendstops command for the additional Z-endstop.
    * Control mainboard cooling fan (anycubic i3m).
    * Changed initial baudrate to 500 kbaud, 1 Mbaud is to fast for
      Anycubic i3m.
    * Auto-baudrate: added new printer profile setting
      'baudRateLimit' for the Anycubic i3m (it does not work
      with 1 Mbaud baudrate).
    * Rework and cleanup ddPrint scripts: Added workaround for
      a problem with the linux cp210x driver used for the
      Anycubic i3m (CP2102 usb-serial chip): avoid reset of
      printer on device-open (cp210x seems to toggle DTR line
      even if '-hupcl' is used).

+ Other changes:
    * Environment: renamed env. var $DDDEVICE to $DDPRINTDEV.
    * Firmware build: Set ARDUINO_PORT from DDPRINTDEV environment var.
    * Added new command "continuosmove" for testing, allow
      simple movements of the printer (without homing) for
      debugging/initial setup.
      Note: no acceleration and no endstop-check - dangerous.
    * Removed unused baudrate commandline switch.
    * Cleanup handling of printer-device ($DDPRINTENV).
    * Firmware: moved pins include files into its own folder.
    * Improved plot_mat_profile.py scipt: use python-argparse, display
      more information.

####################################################################################################

   Sat Jan  1 10:45:26 CET 2022
   ----------------------------

   * Merged next into master, biggest change: ported ddPrint to use python3.

   Thu Dec 30 14:53:31 CET 2021
   ----------------------------

   * Merged python3 port into next branch.
   * Restructured project, moved test gcode files into it's own
     repository: https://github.com/ErwinRieger/ddprint-test-gcode.
   * Build: cleanup Makefiles, added license and moved firmware
     Makefiles into its own folder. Moved common makefile stuff
     into include files.

   Tue Dec 21 14:40:15 CET 2021
   ----------------------------

   Project updates on github.com:ErwinRieger/ddprint:

   Documentation:

   * Describe material profiles in more detail.
   * Describe automatic material profile measurement,
     determine *into-air* and *printing* volumetric flowrate data.
   * Update section about temperatuer-limiter.
   * Update section about flowrate-limiter.
   * Added more pictures and data plots.

   Code fixes:

   * Auto-temp: fix workingpoint commandline parameter, worked the wrong way.
   * Preload: test another way to compute amout of data to pre-download
     to the printer, simply count small moves.
   * Some cleanup.

####################################################################################################
Tue Dec  7 10:40:34 CET 2021

Did some project updates on github.com:ErwinRieger/ddprint:

* Some smaller code fixes and code cleanup.
* plot_mat_profile script: cleanup and improved display
    of material profiles.
* Documentation update (README):
    + Update section about auto-temp feature.
    + Added information in flowratesensor section.
    + Added flowratesensor details section.
    + Added information in material profile section, added some example plots.
    + Added example plots of material profiles.
    + Added more images.

####################################################################################################

Tue Oct 19 22:19:57 CEST 2021
-----------------------------

Drafted a page with some notes about installing ddPrint on an
Ender5 (pro): https://ibrieger.de/ddprint-ender-5.html

20211019_154823.jpg Printed on a Ender5 ddPrinter, Herz Petg, 0.8mm nozzle, 0.25mm layerheight, 65mm/s print speed. 

####################################################################################################

Wed Sep  8 00:19:25 CEST 2021

Reworked flowrate sensor housing:

    * Rotated design to shorten filament path between
      feeder gear wheel and rotary encoder for better response.
    * Made it i bit more compact.

STL files are here: https://github.com/ErwinRieger/ddprint/tree/master/stl

https://github.com/ErwinRieger/ddprint/tree/master/stl/feedsensor_v2_preview_cutopen.png
https://github.com/ErwinRieger/ddprint/blob/master/images/ender5/flowrate_sensor_ender5_assembled.jpg
https://github.com/ErwinRieger/ddprint/blob/master/images/ender5/flowrate_sensor_ender5_with_feeder.jpg

####################################################################################################

Merged *next branch* into master with the following changes:

Porting ddprint to Ender5 (pro):

  * Changes for the Creality melzi board (atmega1284p based).
  * Added thermistor table for epcos 100k ntc.
  * Declared IO-pins in firmware/pins_ender3.h
  * Rework homing:
    + use feedrate and direction for homing from printerprofile.
    + Move away from nozzle after z is homed (for printers that 
      home at z=0. This is to avoid scratching over the bed when
      homing X and Y.
    + Homing: added "4 point mode" for ender.
  * Added new script *thermistor_table.py* to generate thermistor
    tables (c-code).

Other changes:

  * Host: rework *getstatus* and *mon* commands.
  * Host: filament profile measurement:
    + measure2: increase printing speed with fixed
      temperature while monitoring feeder grip.
    + measure2: changes to reduce heating effect of
      heated bed, start measurement on fifth layer.
    + specify minimum grip value on commandline (instead of
      hardcoded value).
    + write measured material profile to ./mat-profile2.add.
  * Host, *removefilament* command: changed feeding
    sequence to avoid filament plug.
  * Host, Experimental: added *reconnect* command.
    To reconnect to a running printer, works after
    download is complete, but not if disconnected
    while downloading stepper data.
  * Host: Added *ddprint version* command.

  * Firmware: cleanup flowrate measurement,
    measure short moves, too.
  * Firmware: added CmdGetVersion command.
  * Firmware, Makefile: new target *make gitversion.cpp*
  * Firmware: set printer state to idle if steppers are
    disabled (cmd *disablesteppers*).
  * Firmware: Update to SdFat-1.1.4 library (USE_SD_CRC enabled).
  * Firmware: Rework mass storage erase: new commands CmdGetCardSize
    and CmdErase. Call erase before printing.
  * Firmware: Sd card init: retry up to 5 times.

  * Many smaller fixes/improvements

####################################################################################################

Merged *next branch* into master with the following changes:

* Feed forward temp control (*PID hinting*, *guided PID*) :-o
  AutoTemp algorithm: set new temperature some time before the new flowrate demand, 
  using the information from the material profile.
* Added a experimental gcode (M901) for part strength (along with new *workingpoint*
  command line parameter) :-o
* Asymmetric PID temperature control: switch between different PID control sets for
  heating (fast) and cooling (a slower PID set to avoid temperature underruns).
* Deflate/zip data downloaded to printer to increase download speed over usb-serial.
  Using python's zlib on the host and uzlib (https://github.com/pfalcon/uzlib) on
  the firmware side.
* Added a second step to material profile measurement (measuretempflowratecurve2):
  Measure hotend performance while doing a real print, in addition to the *into-the-air*
  extrusion measurement.
* Some smaller improvements:
   + Moved printer-, nozzle- and material-profiles into their own
     repository (https://github.com/ErwinRieger/ddprint-profiles).
   + Show print time in CLI and terminal UI (TUI).
   + Show the number of *under-temperature* and *under-grip* warnings in TUI.
   + Added a *printlog* to ddprintui.py: log information about the current
        printjob (gcode info, timestamp, printing time, slicersettings).
   + Added some tools and scripts (plot_mat_profile, ddtool, wrapperscripts).
   + Removed usage of eeprom, configuration now stored on mass storage device (sdcard, usb).
   + And many more...


####################################################################################################

* Feed forward auto Temp: Set new temperature some time before the new flowrate demand.
* "Guided PID temperature control": use the information from material profile to speed up PID response time.
* MeasureTempFlowrateCurve2: Measure hotend performance while doing a real print, in addition to the "into-the-air" extrusion measurement. A new commandline
  parameter *workingPoint* was added to decide where the resulting temp-flowrate curve is. Extended material profiles accordingly.
* Ddprintui: display print duration.


Minor improvements:

* Added CmdSoftStop to gracefully stop a print.
* Rework and cleanup of dwell command and fan-blip.
* Added a class *Timer* to handle timed events cleanly.
* Printer profile: Added new setting ("weakPowerBedTemp") to avoid printer shutdown because of a weak power supply.
* Material profile: Removed "fanPercent" setting, let the slicer do the fan control.
* Added utility *plot_mat_profile.py* to plot measured material profiles using python mathplotlib.

---------------------------------------------------------------------------------------
