My project is a bionic arm designed for disabled people, and hobbyists alike looking to hop into a very cool project. The arm is entirely 3d printed. To build it, you need to buy all the electronic parts listed in this README.md, use the gerber file in the repository to order a PCBA from JLCPCB, print all parts listed in repository's /parts folder, and assemble the arm, which will take 3-4 hours in preferable conditions. To use it, use the code listed in the .ino file, wire all electronics correctly, and boot it up. I'd like to mention that firmware is untested, and there might be plenty of work to do to make sure it works correctly. I haven't received the PCB yet (it's delivering), so I haven't had the chance to test it yet. I will test it as soon as PCB is on my hands. 

I started this project because it is an rare combination of technical flex, genuine usefulness to people in need, and do-ability in execution for someone hard-working and stubborn. It is a way better hobbyist milestone than say, an RC car, a drone, or a hexapod. I will keep adding new versions of the .f3d file because there's always something that needs a little tinkering before someone in actual need can use it in their daily life with comfort. 

Components:
• Electronics
  1. ~330–400 grams of 3d printer filament. Preferably PETG if someone is going to seriously use the arm, and a larger printer like Bambu Lab P1S so plate fits every part comfortably.
  2. AD8232 ECG sensor + gel electrode pads. 
  3. XL4015 buck converter. 
  4. 2S LiPo battery + its charger
  5. XT60 connector + power switch. 
  6. Jumper wires
  7. LED, buttons x3, and RGB LED
  
• Actuators
  1. 5x MG995 servos
  2. 1x MG90 or SG90 servo
   
• Mechanical
   1. Tendons: thin steel wire or dental floss
   2. Elastic cord
   3. ~20 M3 screws
   4. ~10 M2 self-tapping screws
   5. Zip ties
   6. Superglue

In case you don't want to order custom PCB, you have an option to use PCA9685 for servo control, and the standard ESP32 DevBoard. 

• CAD overview:
  
<img width="692" height="650" alt="image" src="https://github.com/user-attachments/assets/49bcce47-bd57-4a71-885b-2f4fd7dc072b" />

<img width="600" height="630" alt="image" src="https://github.com/user-attachments/assets/ae82d36e-eb44-4117-a9b3-4b7c6a24d860" />


The PCB is based on the following: 
1. ESP32-S3 module (WROOM): the microcontroller that runs the firmware
2. USB-C port: programming and serial monitor
3. AMS1117 regulator: turns voltage into 3.3V for the ESP32 and sensor. 
4. J2 screw terminal: battery input
5. J18 screw terminal: servo power 
6. 1000 uF capacitors: smooth the servo power when servos jump. 
7. servo headers 
8. Status LED on GPIO18
9. RGB LED header (J11) on GPIO41
10. Muscle sensor header 
11. FSR header 
12. Board rendering:

...and many more small stuff

Visuals:
<img width="909" height="569" alt="image" src="https://github.com/user-attachments/assets/20dc330c-d962-49e5-8ab0-1a12aac7e3fa" />
<img width="982" height="595" alt="image" src="https://github.com/user-attachments/assets/7e380d0a-d95b-412e-be4b-2cac937e4f68" />



<img width="894" height="1226" alt="pcb_render" src="https://github.com/user-attachments/assets/7b4946ca-f9cf-4f12-af0e-bdbdd841d7e5" />
Schematics:
<img width="1280" height="835" alt="schematics" src="https://github.com/user-attachments/assets/f747f406-7c43-4759-b478-8c5d2bde8f9b" />
