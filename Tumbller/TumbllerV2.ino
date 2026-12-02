





// définition des librairies
#include <Arduino.h>
#include "PinChangeInt.h"
#include "Pins.h"
#include "mode.h"
#include "Command.h"
#include "BalanceCar.h"
#include "Ultrasonic.h"
#include "voltage.h"

unsigned long start_prev_time = 0;
unsigned long boot_start_time = 0;
boolean carInitialize_en = true;      // valide l'initialisation du robot
boolean auto_start_triggered = false; // évite de relancer l'entrée en équilibre à 2s

// lance la fonction correspondant au mode actif du robot
void functionMode()
{
 switch (function_mode)
 {
 case IDLE:
   break;
 case OBSTACLE:
   obstacleAvoidanceMode(); // mode d'évitement des obstacles
   break;
 case FOLLOW:
   followMode(); // mode de suivi de voiture de tête
   break;
 case BLUETOOTH: // mode de contrôle via Bluetooth
   break;
 case FOLLOW2:
   followMode2(); // mode de suivi de voiture suiveuse
   break;
 default:
   break;
 }
}

// règle les vitesses et gère les états 
void setMotionState()
{
 switch (motion_mode)
 {
 case FORWARD:
   switch (function_mode)
   {
   case FOLLOW:
     setting_car_speed = 20;
     setting_turn_speed = 0;
     break;
   case FOLLOW2:
     setting_car_speed = 20;
     setting_turn_speed = 0;
     break;
   case BLUETOOTH:
     setting_car_speed = 80;
     setting_turn_speed = 0;
     break;
   case IRREMOTE:
     setting_car_speed = 80;
     setting_turn_speed = 0;
     break;
   default:
     setting_car_speed = 40;
     setting_turn_speed = 0;
     break;
   }
   break;

 case BACKWARD:
   switch (function_mode)
   {
   case FOLLOW:
     setting_car_speed = -20;
     setting_turn_speed = 0;
     break;
   case FOLLOW2:
     setting_car_speed = -20;
     setting_turn_speed = 0;
     break;
   case BLUETOOTH:
     setting_car_speed = -80;
     setting_turn_speed = 0;
     break;
   case IRREMOTE:
     setting_car_speed = -80;
     setting_turn_speed = 0;
     break;
   default:
     setting_car_speed = -40;
     setting_turn_speed = 0;
     break;
   }
   break;

 case TURNLEFT:
   switch (function_mode)
   {
   case FOLLOW:
     setting_car_speed = 0;
     setting_turn_speed = 50;
     break;
   case FOLLOW2:
     setting_car_speed = 0;
     setting_turn_speed = 50;
     break;
   case BLUETOOTH:
     setting_car_speed = 0;
     setting_turn_speed = 80;
     break;
   case IRREMOTE:
     setting_car_speed = 0;
     setting_turn_speed = 80;
     break;
   default:
     setting_car_speed = 0;
     setting_turn_speed = 50;
     break;
   }
   break;

 case TURNRIGHT:
   switch (function_mode)
   {
   case FOLLOW:
     setting_car_speed = 0;
     setting_turn_speed = -50;
     break;
   case FOLLOW2:
     setting_car_speed = 0;
     setting_turn_speed = -50;
     break;
   case BLUETOOTH:
     setting_car_speed = 0;
     setting_turn_speed = -80;
     break;
   case IRREMOTE:
     setting_car_speed = 0;
     setting_turn_speed = -80;
     break;
   default:
     setting_car_speed = 0;
     setting_turn_speed = -50;
     break;
   }
   break;

 case STANDBY: // mode roues libres / équilibre sur place
   setting_car_speed = 0;
   setting_turn_speed = 0;
   break;

 case STOP: // repasse en IDLE/STANDBY après 1s si le robot est dans la zone d'équilibre
   if (millis() - start_prev_time > 1000)
   {
     function_mode = IDLE;
     if (balance_angle_min <= kalmanfilter_angle && kalmanfilter_angle <= balance_angle_max)
     {
       motion_mode = STANDBY;
     }
   }
   break;

 case START: // active STANDBY après 2s si l'angle est bon, sinon ça coupe les moteurs 
   if (millis() - start_prev_time > 2000)
   {
     if (balance_angle_min <= kalmanfilter_angle && kalmanfilter_angle <= balance_angle_max)
     {
       car_speed_integeral = 0;
       setting_car_speed = 0;
       motion_mode = STANDBY;
     }
     else
     {
       motion_mode = STOP;
       carStop();
     }
   }
   break;

 default:
   break;
 }
}

// traite la touche reçue pour changer de mode de mouvement ou de fonctionnement
void keyEventHandle()
{
 if (key_value != '\0')
 {
   key_flag = key_value;

   switch (key_value)
   {
   case 's':
     motion_mode = STANDBY;
     break;
   case 'f':
     motion_mode = FORWARD;
     break;
   case 'b':
     motion_mode = BACKWARD;
     break;
   case 'l':
     motion_mode = TURNLEFT;
     break;
   case 'i':
     motion_mode = TURNRIGHT;
     break;
   case '1':
     function_mode = FOLLOW;
     follow_flag = 0;
     follow_prev_time = millis();
     break;
   case '2':
     function_mode = OBSTACLE;
     obstacle_avoidance_flag = 0;
     obstacle_avoidance_prev_time = millis();
     break;
   case '3':
   rgb_loop:
     key_value = '\0';
     break;
   case '4':
     function_mode = IDLE;
     motion_mode = STOP;
     carBack(110);
     delay((kalmanfilter_angle - 30) * (kalmanfilter_angle - 30) / 8);
     carStop();
     start_prev_time = millis();
     //rgb.brightRedColor();
     break;
   case '5':
     if (millis() - start_prev_time > 500 && kalmanfilter_angle >= balance_angle_min)
     {
       start_prev_time = millis();
       motion_mode = START;
     }
     break;
   case '0':
     function_mode = FOLLOW2;
     follow_flag = 0;
     follow_prev_time = millis();
     break;
   case '*':
     break;
   case '#':
     break;
   default:
     break;
   }

   if (key_flag == key_value)
   {
     key_value = '\0';
   }
 }
}

// initialise les capteurs et les moteurs au démarrage
void setup()
{
 ultrasonicInit(); // appel de la fonction ultrasonicInit dans "ultrasonic.h"
 //rgb.initialize(); // initialisation des LEDs
 //voltageInit();
 boot_start_time = millis();
 start_prev_time = boot_start_time;
 carInitialize(); // définit en sortie la PWM et les roues
}

// boucle principale : lecture entrées, gestion des modes, sécurité au boot et mise en équilibre
void loop()
{
 getKeyValue();
 getBluetoothData(); // commandes par bluetooth
 keyEventHandle();
 getDistance(); // mesure de distance (ultrasons)
 setMotionState();
 functionMode();
 checkObstacle(); // détection d'obstacle
 //rgb.blink(100);

 if (millis() - boot_start_time < 10)
 {
   function_mode = IDLE;
   motion_mode = STOP;
   carStop(); // coupe la PWM au démarrage
 }

 if (!auto_start_triggered && (millis() - boot_start_time >= 2000)) // entrée en équilibre après 2s
 {
   auto_start_triggered = true;
   start_prev_time = millis();
   key_value = '5';
 }
}
