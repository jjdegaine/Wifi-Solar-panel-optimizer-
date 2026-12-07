---
marp: false
theme: default
title: Solar Panel Optimizer with WiFi Slave SSR
html: true
---

# Solar Panel Optimizer with WiFi Slave SSR

    The goal of this website is to explain why and how I created a solar panel optimizer with a WiFi slave SSR (solid-state relay).
    First of all, I decided to install solar panels to offset the energy needed by the swimming pool pump.

    The pump is rated at 1.1 kW, so I installed 4 × 250 W solar panels on the roof of a firewood storage shed.

[solar panel website](https://www.oscaro-power.com/kit-solaire-autoconsommation/706-3835-kit-solaire-autoconsommation-le-petit-kit-meilleur-prix.html#/175-nombre_de_panneau_kit-4/768-type_de_fixation-fibrociment)



    Because of grid regulations, I realized that excess energy must not be fed back into the grid.

    This will happen in winter (no swimming) and in spring or autumn, when the pool pump runs

    only 3 or 4 hours per day.

    It may also happen in summer, when the pump runs 6 or 7 hours per day.

    In winter, the excess energy could be used to heat my workshop in the basement.

    In the other seasons, this excess energy could power a second small pump for a waterfall and a pool heater.

    Below is my home's electrical wiring.

![Home electrical wiring diagram](home_eletric_wiring.jpg)

    Many thanks to my colleagues Xavier, Nabil, Régis and Benjamin.

    Please note that this is my first hardware and software project since my PhD, forty years ago...



# Optimizer description

The issue was my existing electrical wiring, so I decided to create a solar panel optimizer with a WiFi slave SSR. See the description of my home's electrical wiring above.

Many optimizers exist, both commercial products and DIY projects. Commercial optimizers are quite expensive and not very efficient. After several weeks of reading websites and DIY optimizer write-ups, I decided to create my own project, and it was great fun!

The solar panel optimizer is based on an ESP32-DEVKITC-32U development board, which is compatible with Arduino. Existing DIY projects are based on Arduino boards.

 [mk2pvrouter](https://mk2pvrouter.co.uk/index.html)

 [ptiwatt](http://ptiwatt.kyna.eu/?post/2018/07/23/Fabriquer-un-power-router)

 [forum photovoltaique](http://forum-photovoltaique.fr/viewtopic.php?f=18&t=38146)


The ESP32 module integrates a 32-bit dual-core processor and WiFi connectivity.
One core is used for the power calculation and the other for the WiFi link.
The power calculation is mainly based on the ptiwatt router.



# Hardware description


A power supply provides +8 V and a regulated +5 V.

![Power supply schematic](power_supply.jpg)

An H11A1 optocoupler detects the mains zero crossing and triggers an interrupt.

![Zero-cross detection schematic](Zero_cross_detection.jpg)

A small phase shift is compensated in software (dimthreshold). The falling edge is masked in software (first_it_zero_cross).

![Zero-cross interrupt timing](Zero_cross_detection_IT.jpg)

Voltage and current are measured using the ADC, with a 3.3 V/2 offset.

![Voltage and current measurement schematic](UI_measurement.jpg)

A control output drives the SSR.

![SSR control schematic](SSR_control.jpg)

The full schematic is available on GitHub.

![Full schematic](schema.jpg)


The first version of the PCB has been tested and needs some modifications. The updated version has not been tested yet.

The Gerber files for both versions are available on GitHub.

PCB supplier: [jlcpcb](https://jlcpcb.com/)

Component suppliers: mainly AliExpress, and friends...




# Software description


    See the comments in the source code :-)

[github](https://github.com/jjdegaine/Wifi-Solar-panel-optimizer-)

There is one program for the server and one for the client.

The ESP32 needs a specific board package in the Arduino IDE.
See the link below to install it.

[esp32 install](https://randomnerdtutorials.com/installing-the-esp32-board-in-arduino-ide-windows-instructions/)

I use an ESP32 Dev Module board: [ESP32 devkit](https://www.tme.eu/fr/details/esp32-devkitc-32u/outils-pour-transmission-de-donnees/espressif/)

Some other libraries are needed. I don't remember exactly which ones are mandatory and which were installed only for testing.

![Arduino libraries (1/3)](libraries_1.jpg)

![Arduino libraries (2/3)](libraries_2.jpg)

![Arduino libraries (3/3)](libraries_3.jpg)

The software needs some calibration, depending on the components used.

    Measure the ADC values at 0 V and 0 A (voltage and current) using the "testminmax_esp32" sketch, then update the values below.
    Connect the ESP board to a PC with a USB cable, WITHOUT mains power.
    ADC values are displayed in a terminal (such as HyperTerminal at 115200 baud).

```c++
//

float ADC_V_0V = 467 ;
float ADC_I_0A = 467 ;
```


    Measure the zero-cross interrupt shift using the "dim final" sketch, then update the value.
    Connect an incandescent lamp to the SSR. At startup with DIM=0, the lamp is on. DIM then slowly increases, and at some point the lamp suddenly turns off. Note the DIM value shown on the LCD.
    The default value is dimthreshold=30.

```c++
byte dimthreshold=30 ;	// dimthreshold: value added to dim to compensate for phase shift
```
    Download the final software (PowerRouter_v2.0 or client_v2.0).
    Measure the mains voltage and adjust the Vcalibration value. Voltage and current can be displayed on the OLED using switch SW2.

    ==> Vcalibration
```c++
float Vcalibration     = 0.90;   // to obtain the exact mains value
```

    Measure the mains current using a known load and adjust the Icalibration value.

    ==> Icalibration
```c++
float Icalibration     = 93;     // current in milliamperes
```
The board is now ready to use.

WiFi

    UDP is used to reduce data traffic: only the power value is transmitted, with an acknowledgment from the client.

    The power value is transmitted every 50 ms (byte send_UDP_max).

    A time-to-live (TTL) counter is used to monitor WiFi activity and restart the link if needed.

    A small M5Stack module can be used as a remote display.

    WiFi parameters to modify:

```c++
const char *ssid = "BB9ESERVER";   // example only, change this
const char *password = "BB9ESERVER";  // example only, change this
```
