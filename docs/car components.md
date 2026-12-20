# Liste des composants des voitures

## Nouvelles voitures (Sorbonne1 et Sorbonne2)

- ESC : Hobbywing THW-1060-RTR
- Lidar : SLAMTEC RPLIDAR C1
- batteries : 2 * NiMH 7.2 V 
- Sonar : SFR10
- Dynamixel : HerkuleX
- capteur IR : None
- accéléoromètre/gyromètre : Bosh BNO055
- Fourche optique : TT Electronics OPB815L, OPB815WZ Series
- STM32 : NUCLEO-G431KB, équipée d’un STM32G431KBT6U
- camera : module camera Raspberry Pi

## Anciennes voitures

- ESC : Tamiya ESC TBLE-04S
- batteries : T04S
- moteur prop : Mabuchimotor RS540SH Ref:BD109829
- dynamixel : AX-12A
- capteur IR : Sharp GP2Y0A41SK0F
- accéléoromètre/gyromètre : Bosh BNO055
- Fourche optique : TT Electronics OPB815L, OPB815WZ Series
- STM32 : Nucleo 432 KC
- LIDAR : SLAMTEC RPLIDAR A2M12

Note : 

    Paramètres à configurer dans :

    - teleop.launch life : set cmd_dir_node's **'baudrate'** to **1000000**
    - l'EEPROM du dynamixel par le logiciel Dynamixel Wizard (branchement : dynamixel <-> U2D2 <-> PC)

            id = 1
            baudrate = 1000000 # (bolide 1 : 115200)

    Remarque : si le moteur génère des parasites dans le TTL -> diminuer le baudrate