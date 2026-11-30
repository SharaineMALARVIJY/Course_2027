/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2023 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "adc.h"
#include "i2c.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "CoVAPSy_buzzer.h"
#include "CoVAPSy_HerkuleX.h"
#include "CoVAPSy_bno055.h"
#include "CoVAPSy_TF051.h"
#include "CoVAPSy_AX12.h"
#include <string.h>
#include <stdio.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define BP_ENFONCE 0
#define BP_RELACHE 1
#define DISTANCE_1_TOUR_AXE_TRANSMISSION_MM 79
#define ADDRESS_SRF10 0x70
#define CHIEN_DE_GARDE 1
#define AFFICHAGE 1

//voitureraphael
//#define DIR_TYPE 'H' //HERKULEX
//#define MOT1 1
//#define DIR_MILIEU 0
//#define DIR_GAUCHE 0 //ATTENTION, GAUCHE ET DROITE INVERSEE SUR CETTE VOITURE
//#define DIR_DROITE 0
//#define ANGLE_MAX 1
//#define VAR_0 1500 //La plupart des variateurs sont a 1
//#define VAR_MAX_AV 1200
//#define VAR_MIN_AV 1460
//#define VAR_MIN_AR 1580

//voitureemile
#define DIR_TYPE 'H' //HERKULEX
#define MOT1 0xFE
#define DIR_MILIEU 5
#define DIR_GAUCHE 35
#define DIR_DROITE -25
#define ANGLE_MAX 25
#define VAR_0 1480 //La plupart des variateurs sont a 1
#define VAR_MAX_AV 1850
#define VAR_MIN_AV 1545
#define VAR_MIN_AR 1370


//voituresorbonne1
//#define DIR_TYPE 'H' //HERKULEX
//#define MOT1 0xFE
//#define DIR_MILIEU 5
//#define DIR_GAUCHE 35
//#define DIR_DROITE -25
//#define ANGLE_MAX 25
//#define VAR_0 1480 //La plupart des variateurs sont a 1
//#define VAR_MAX_AV 1850
//#define VAR_MIN_AV 1545
//#define VAR_MIN_AR 1370

//voituresorbonne2
//#define DIR_TYPE 'H' //HERKULEX
//#define MOT1 0xFE
//#define DIR_MILIEU 0
//#define DIR_GAUCHE 25
//#define DIR_DROITE -30
//#define ANGLE_MAX 25
//#define VAR_0 1480 //La plupart des variateurs sont a 1
//#define VAR_MAX_AV 1800
//#define VAR_MIN_AV 1555
//#define VAR_MIN_AR 1390

//voituresorbonne3
//#define DIR_TYPE 'H' //HERKULEX
//#define MOT1 0xFE
//#define DIR_MILIEU -5
//#define DIR_GAUCHE 30
//#define DIR_DROITE -25
//#define ANGLE_MAX 25
//#define VAR_0 1480 //La plupart des variateurs sont a 1
//#define VAR_MAX_AV 1800
//#define VAR_MIN_AV 1550
//#define VAR_MIN_AR 1390

//voitureGundam
//#define DIR_TYPE 'P' //PWM
//#define MOT1 1
//#define DIR_MILIEU 1630
//#define DIR_GAUCHE 1400
//#define DIR_DROITE 1840
//#define ANGLE_MAX 20
//#define VAR_0 1500
//#define VAR_MAX_AV 1850
//#define VAR_MIN_AV 1575
//#define VAR_MIN_AR 1390

//voitureChameau (IVGC)
//#define DIR_TYPE 'P' //PWM
//#define MOT1 1
//#define DIR_MILIEU 1630
//#define DIR_GAUCHE 1400
//#define DIR_DROITE 1870
//#define ANGLE_MAX 20
//#define VAR_0 1445
//#define VAR_MAX_AV 1800
//#define VAR_MIN_AV 1510
//#define VAR_MIN_AR 1360

//voitureMaxime
//#define DIR_TYPE 'H' //PWM
//#define MOT1 0xFE
//#define DIR_MILIEU -5
//#define DIR_GAUCHE 30
//#define DIR_DROITE -25
//#define ANGLE_MAX 25
//#define VAR_0 1500
//#define VAR_MAX_AV 1850
//#define VAR_MIN_AV 1560
//#define VAR_MIN_AR 1430

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
	uint8_t donnees_Tx_i2c[8];
	uint8_t donnees_Rx_i2c[8];
char caractere_recu;
float vitesse_mesuree_m_s = 0;
float vitesse_consigne_m_s = 0;
int32_t vitesse_consigne_mm_s = 0;
int32_t vitesse_mesuree_mm_s = 0;
int32_t direction_consigne_deg = 0;
float Kp = 0.050;
float Ti = 0.4;
float Tesur2Ti=0;
float echelon_consigne_m_s = 2;
float echelon_commande = 0.0;
float commande;
uint32_t echelon = 0;
uint8_t drapeau;
char message[16];
int32_t direction_recu=0;
int32_t vitesse_recu=0;
uint32_t chien_de_garde=0,i;
int16_t roll, distance_US=0;
uint8_t temp;
static u8g_t u8g;
uint32_t tensionBatterie;
int32_t   direction_consigne_degHerkuleX;
int8_t esc_state = 0;//état ESC: -2=Freine en Arrière, -1=Reverse, 0=Neutre, 1=Forward, 2=Freine en Avant
int32_t vitesse_signee_mm_s = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
void cmd_vitesse_0_1(float commande_0_1);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */
	uint8_t data_T_on[2],data_ACK[2];
	uint32_t bp1,bp2,bp1_old=0,bp2_old=0;
	echelon = 0.5;
	Tesur2Ti = 20e-3/(2*Ti);
	uint32_t vitesse_a_envoyer;
	char text[150];
	uint32_t dc=1500;

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_TIM1_Init();
  MX_TIM2_Init();
  MX_TIM4_Init();
  MX_USART1_UART_Init();
  MX_TIM6_Init();
  MX_USART2_UART_Init();
  MX_TIM7_Init();
  MX_ADC2_Init();
  MX_I2C1_Init();
  /* USER CODE BEGIN 2 */
	HAL_TIM_Base_Start_IT(&htim2);
	HAL_TIM_IC_Start_IT(&htim2, TIM_CHANNEL_1);
	HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
	__HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_4, DIR_MILIEU);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4);

	HAL_UART_Receive_IT(&huart2, (uint8_t*) &caractere_recu, 1);
	vitesse_consigne_m_s = 0.0;
	direction_consigne_deg = 0;
	cmd_vitesse_0_1(0);
	buzzer_start();


	bno055_init();
//	uint8_t bno_id = bno055_lecture_8bits(BNO055_CHIP_ID);


	HAL_TIM_Base_Start_IT(&htim6);
	///////////////////////////////////////////////////////////////////
	tf051_init(&u8g);
	echelon = 0;
	buzzer_start();
	buzzer_start_frequency_Hz(440);
	HAL_Delay(1000);
	buzzer_stop();
	buzzer_start_frequency_Hz(880);
	HAL_Delay(1000);
	buzzer_stop();

	//initialisation
	data_ACK[0] = 1;
	data_T_on[0] = 0x60;



	if (DIR_TYPE == 'H') {
		//resetHerkuleX(MOT1);

		//commandes en positions
		ecritureRAMHerkuleX(MOT1, 0x01, data_ACK, 1);
		for (i = 0; i < 1000; i++)
			;
		ecritureRAMHerkuleX(MOT1, 52, data_T_on, 1);
		for (i = 0; i < 1000; i++)
			;
		data_T_on[0] = 0x10;
		ecritureRAMHerkuleX(MOT1, 9, data_T_on, 1);
		for (i = 0; i < 1000; i++)
			;
		//mise à la position 0 du moteur
		controlPositionIJOGHerkuleX(MOT1, 0, 0x00);
		for (i = 0; i < 1000; i++)
			;
	}
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
	HAL_ADC_Start(&hadc2);
  sprintf(text,"Consigne du type v(vitesse)d(direction)\r avec vitesse sur 5 caracteres et offset de 4000 et direction sur 3 v05000d100\r\n"); //Data to send
  HAL_UART_Transmit(&huart2,(uint8_t*)text,strlen(text),10);// Sending in normal mode
  //attente de la fin de la conversion ADC, si jamais ce n'est pas encore fini
  		while (HAL_ADC_PollForConversion(&hadc2, 100) != HAL_OK);
  		tensionBatterie = (uint32_t) (HAL_ADC_GetValue(&hadc2) * 2.53);

	u8g_FirstPage(&u8g);
	do {
		u8g_SetFont(&u8g, u8g_font_profont12);
		sprintf(text, "--CoVAPSy 2026--");
		u8g_DrawStr(&u8g, 0, 36, text);
		sprintf(text, "Vbat : %5u mV", (unsigned int) tensionBatterie);
		u8g_DrawStr(&u8g, 0, 48, text);
	} while (u8g_NextPage(&u8g));

  while (1)
  {
		HAL_Delay(10);
		int16_t yaw_raw = bno055_lecture_16bits(EULER_HEADING_16bits);
		HAL_Delay(10);
		int16_t yaw_rate_raw = bno055_lecture_16bits(GYRO_Z_16bits);

		//Demande Lecture ultrason
		donnees_Tx_i2c[0] = 0x00;
		donnees_Tx_i2c[1] = 0x51;
//		while (HAL_I2C_GetState(&hi2c1) != HAL_I2C_STATE_READY)	;
//		HAL_I2C_Master_Transmit(&hi2c1, (uint16_t) ADDRESS_SRF10 << 1, donnees_Tx_i2c, 2, 1000);

		//demarrage de la conversion ADC pour la mesure de tension batterie
		HAL_ADC_Start(&hadc2);

		bp1 = HAL_GPIO_ReadPin(BP1_GPIO_Port, BP1_Pin);
		bp2 = HAL_GPIO_ReadPin(BP2_GPIO_Port, BP2_Pin);
		if ((bp1 == BP_ENFONCE) && (bp1_old == BP_RELACHE)) {
			//cmd_vitesse_0_1(0.1);
			//vitesse_consigne_mm_s = 1000;
			//direction_consigne_deg=10;
//		__HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, vitesse_consigne_mm_s);
			//POUR CALIBRATION DIRECTION
		  dc+=10;
		  //__HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_4, dc);
		}
		if ((bp2 == BP_ENFONCE) && (bp2_old == BP_RELACHE)) {
			//buzzer_gamme();
			//cmd_vitesse_0_1(0);
			//direction_consigne_deg=0;
			//vitesse_consigne_mm_s = 0;
		  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 1500);
			//POUR CALIBRATION DIRECTION
		  dc-=10;
//		  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_4, dc);
		}

		vitesse_signee_mm_s = vitesse_mesuree_mm_s;

        if (esc_state < 0) {
            vitesse_signee_mm_s = -vitesse_mesuree_mm_s;
        }
        vitesse_a_envoyer = (uint32_t)(vitesse_signee_mm_s + 4000);

		sprintf(text, "v%5uu%3ub%4uy%6dw%6d\r\n",
		        (unsigned int)vitesse_a_envoyer,
		        (unsigned int)distance_US,
		        (unsigned int)tensionBatterie,
				yaw_raw,
				yaw_rate_raw);

		HAL_UART_Transmit(&huart2, (uint8_t*)text, strlen(text), 10);
		HAL_Delay(100);
		if (AFFICHAGE == 1){
			u8g_FirstPage(&u8g);
			do {
				u8g_SetFont(&u8g, u8g_font_profont12);
				sprintf(text, "--CoVAPSy 2026--");
				u8g_DrawStr(&u8g, 0, 12, text);
				sprintf(text, "vit : %5d mm/s", (int) vitesse_mesuree_mm_s);
				u8g_DrawStr(&u8g, 0, 24, text);
				sprintf(text, "Vbat : %5u mV", (unsigned int) tensionBatterie);
				u8g_DrawStr(&u8g, 0, 36, text);
				sprintf(text, "yaw_raw : %4d", yaw_raw);
				u8g_DrawStr(&u8g, 0, 48, text);
				sprintf(text, "yaw_rate_raw : %5d", yaw_rate_raw);
				u8g_DrawStr(&u8g, 0, 60, text);
			} while (u8g_NextPage(&u8g));
		}
		else HAL_Delay(100);

//		//attente de la fin de la conversion ADC, si jamais ce n'est pas encore fini
		while (HAL_ADC_PollForConversion(&hadc2, 100) != HAL_OK);
		tensionBatterie = (uint32_t) (HAL_ADC_GetValue(&hadc2) * 2.53);
//
//		donnees_Tx_i2c[0] = 0x02;
//		while (HAL_I2C_GetState(&hi2c1) != HAL_I2C_STATE_READY);
//		HAL_I2C_Master_Transmit(&hi2c1, (uint16_t) ADDRESS_SRF10 << 1,donnees_Tx_i2c, 1, 1000);
//		while (HAL_I2C_GetState(&hi2c1) != HAL_I2C_STATE_READY);
//		HAL_I2C_Master_Receive(&hi2c1, (uint16_t) ADDRESS_SRF10 << 1,donnees_Rx_i2c, 2, 1);
//		distance_US = (uint16_t) (donnees_Rx_i2c[0] << 8) + donnees_Rx_i2c[1];


		bp1_old = bp1;
		bp2_old = bp2;


    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1_BOOST);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV4;
  RCC_OscInitStruct.PLL.PLLN = 85;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */



void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
	static uint8_t etat=1;
	static int erreur=0;
	static uint32_t cpt=0;

	HAL_UART_Receive_IT(&huart2,(uint8_t*)&caractere_recu,1);
	if(caractere_recu=='\r') {
		strcat(message,&caractere_recu);
		if (cpt!=3) erreur=1;//3 caractère pour la direction
		if (erreur==1){
			uint8_t Testbis[20]= "Erreur ";
			strcat((char *)Testbis,message);
			HAL_UART_Transmit(&huart2,Testbis,sizeof(Testbis),10);// Sending in normal mode
//			uint8_t Test[] = "\r\nConsigne du type v(vitesse)d(direction)\r avec direction et vitesse sur 5 caractères\r\n"; //Data to send
//			HAL_UART_Transmit(&huart2,Test,sizeof(Test),10);// Sending in normal mode
			vitesse_recu=4000;
			direction_recu=90;
		}
		else chien_de_garde=0;
		vitesse_consigne_mm_s=vitesse_recu-4000;
		direction_consigne_deg=direction_recu-90;
		vitesse_recu=0;
		direction_recu=0;
		message[0]='\0';
		erreur=0;
		cpt=0;
	}
	else if(caractere_recu=='v') {
		etat=1;
		strcat(message,&caractere_recu);
	}
	else if (caractere_recu=='d') {
		etat=0;
		strcat(message,&caractere_recu);
		if (cpt!=5) erreur=1;//5 caractère pour la vitesse
		cpt=0;
	}
	else{
		cpt++;
		if (etat==0){
			direction_recu=direction_recu*10+caractere_recu-'0';
		}
		else{
			vitesse_recu=vitesse_recu*10+caractere_recu-'0';
		}
		if(cpt<15) strcat(message,&caractere_recu);
	}
}


void cmd_vitesse_0_1(float commande_0_1)
{
	uint32_t dc; //min 1560 et max 1720
	if (commande_0_1 == 0.0)
	{
		dc = VAR_0; //valeur vaoiture maxime (1500 sinon)
	}
	else if (commande_0_1 > 0.0)
	{
		dc = VAR_MIN_AV + commande_0_1*(VAR_MAX_AV-VAR_MIN_AV);//1560 puis 1800 1560 valeur voiture maxime  sinon)
	}										//1555 puis 1720 1570 pour voitureMathis et Florian
	else if (commande_0_1 < 0.0)
	{
		dc = VAR_MIN_AR + commande_0_1*(VAR_MAX_AV-VAR_MIN_AV);//valeur voiture maxime
											// voiture Mathis et Florian (1430 et 1570)
	}
	dc=dc<1000?1000:dc;
	dc=dc>2000?2000:dc;
	__HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, dc);
}


void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef* htim)
{
	static uint32_t mesure_precedente_us=0, mesure_us, indice=0, i;
	static uint32_t tableau_intervalles_us[16]={};
	static float coefficient_distance_par_intervalle_us = DISTANCE_1_TOUR_AXE_TRANSMISSION_MM *1000 / 16.0;
	static uint32_t somme_intervalles_us = 0;
	uint32_t nb_intervalles=0;
	//HAL_GPIO_WritePin(LED1_GPIO_Port, LED1_Pin,1);
	mesure_us = __HAL_TIM_GET_COMPARE(&htim2, TIM_CHANNEL_1); // ou TIM2->CCR1
	if((mesure_us-mesure_precedente_us) >= 300) //si mesure cohérente (pas un glitch):
	{
		if((mesure_us > (mesure_precedente_us+100000)) || ((mesure_us-100000) > mesure_precedente_us)) //cas d'un nouveau départ
		{
			for(indice=0;indice<16;indice++)
			{
				tableau_intervalles_us[indice] = 0;
			}
			indice=0;
		}
		else //cas où on tourne depuis plus d'un intervalle
		{
			drapeau = 1;
			tableau_intervalles_us[indice] = mesure_us - mesure_precedente_us; //on sauvegarde la nouvelle mesure dans le tableau
			//On fait une moyenne sur 10 ms au plus ou 16 valeurs.
			somme_intervalles_us = 0;
			i= indice;
			do{
				if(tableau_intervalles_us[i]==0)
						break;
				somme_intervalles_us += tableau_intervalles_us[i];
				i = (i - 1)%16;
				nb_intervalles++;
			}while ((somme_intervalles_us<10000) && (nb_intervalles < 16));
			indice = (indice+1)%16; // on incrémente l'indice avec retour à 0 pour indice = 16
			vitesse_mesuree_m_s = coefficient_distance_par_intervalle_us * nb_intervalles / somme_intervalles_us;
			vitesse_mesuree_mm_s = 1000*vitesse_mesuree_m_s;
		}
		mesure_precedente_us = mesure_us;
	}
	//HAL_GPIO_WritePin(LED1_GPIO_Port, LED1_Pin,0);
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef* htim)
{

	if(CHIEN_DE_GARDE == 1) chien_de_garde++;

	float mesure, consigne, erreur ;
	static float commande_ancien, erreur_ancien;
	static uint32_t drapeau_recule = 0, dc=1500,drapeau_recule2=0;
	static uint32_t voiture_semble_arretee = 0;
	HAL_GPIO_WritePin(LED2_GPIO_Port, LED2_Pin,1);

	//Pour aller à 0.1 m/s, il faudrait remettre la vitesse à 0 si arrêt chaque 2 cycles
	//	A 0.1 m/s il y a 30 ms entre deux fronts.
	if (drapeau == 1)
	{
		drapeau = 0;
		mesure = vitesse_mesuree_m_s;
		voiture_semble_arretee = 0;
	}
	else if (voiture_semble_arretee == 0 ) //la voiture n'a pas envoye de mesure depuis 1 cycle = 20ms
	{
		drapeau = 0;
		mesure = vitesse_mesuree_m_s;
		voiture_semble_arretee = 1;
	}
	else //la voiture n'a pas envoye de mesure depuis 2 cycles = 40ms
	{
		mesure = 0;
		vitesse_mesuree_m_s=0;
		vitesse_mesuree_mm_s = 1000* vitesse_mesuree_m_s;
//		erreur_ancien = 0;
//		commande_ancien = 0;
		voiture_semble_arretee = 1;
	}
	vitesse_consigne_m_s = ((int32_t)vitesse_consigne_mm_s)/1000.0;
	consigne = vitesse_consigne_m_s;
	if (chien_de_garde>=100) consigne=0; //100 equivalent à 2 secondes

	erreur = consigne - mesure;
	commande = commande_ancien + Kp*(1+Tesur2Ti)*erreur + Kp*(Tesur2Ti-1)*erreur_ancien;

	if ((consigne<0) && drapeau_recule < 10){
		cmd_vitesse_0_1(-10.0);
		drapeau_recule++;
		esc_state = 2; // [Freine en Forward] Premier coup de patin
	}
	else if ((consigne<0) && (drapeau_recule>=10) && (drapeau_recule<20)) {
		drapeau_recule++;
		cmd_vitesse_0_1(0);
		esc_state = 0; // [Neutre] Temps mort de sécurité
	}
	else if (consigne<0 && drapeau_recule==20){
		commande=-0.3;
		cmd_vitesse_0_1(commande);
		esc_state = -1; // [Reverse] Marche arrière active en boucle ouverte
	}
	else if ((consigne >=0)&&(drapeau_recule==20)&&(vitesse_mesuree_mm_s!=0)){
		commande=0;
		cmd_vitesse_0_1(commande);
		drapeau_recule2=50;
		esc_state = -2; // [Freine en Reverse] On coupe les gaz en reculant
	}
	else if((consigne >=0) && (drapeau_recule2 > 0) && (vitesse_mesuree_mm_s==0)){
		commande=0;
		cmd_vitesse_0_1(commande);
		if(drapeau_recule>0) drapeau_recule--;
		drapeau_recule2--;
		esc_state = 0; // [Neutre] Attente de la fin de la tempo à l'arrêt
	}
	else if (consigne == 0){
		commande=0;
		cmd_vitesse_0_1(commande);
		esc_state = 0; // [Neutre] Point mort classique
	}
	else{
		cmd_vitesse_0_1(commande);
		drapeau_recule=0;
		drapeau_recule2=0;
		esc_state = 1; // [Forward] Marche avant active
	}
	commande_ancien = commande;
	erreur_ancien = erreur;

	////////////////////Direction////////////////////
	if (DIR_TYPE == 'A') {
			if (direction_consigne_deg < -18) direction_consigne_deg = -18;
			if (direction_consigne_deg > 18) direction_consigne_deg = 18;
			AX12_SetGoal(direction_consigne_deg);
	}
	if (DIR_TYPE == 'H') {
			if(direction_consigne_deg < -ANGLE_MAX) direction_consigne_deg = -ANGLE_MAX;
			if (direction_consigne_deg > ANGLE_MAX) direction_consigne_deg = ANGLE_MAX;

			if (direction_consigne_deg <=0) direction_consigne_degHerkuleX = direction_consigne_deg * (DIR_MILIEU-DIR_DROITE)/ANGLE_MAX;
			else  direction_consigne_degHerkuleX = direction_consigne_deg * (DIR_GAUCHE - DIR_MILIEU)/ANGLE_MAX;

			controlPositionIJOGHerkuleX(MOT1, -(int) direction_consigne_degHerkuleX, 0);
	}
	if (DIR_TYPE == 'P') {
		if (direction_consigne_deg >= 0)		  // GAUCHE
		{
			dc = DIR_MILIEU	+ (float) direction_consigne_deg / ANGLE_MAX * (DIR_GAUCHE - DIR_MILIEU);
		}
		if (direction_consigne_deg < 0)		  // DROITE
		{
			dc = DIR_MILIEU	- (float) direction_consigne_deg / ANGLE_MAX * (DIR_DROITE - DIR_MILIEU);
		}
		if (DIR_GAUCHE < DIR_DROITE) {
			dc = dc < DIR_GAUCHE ? DIR_GAUCHE : dc;
			dc = dc > DIR_DROITE ? DIR_DROITE : dc;
		}
		if (DIR_DROITE < DIR_GAUCHE) {
			dc = dc < DIR_DROITE ? DIR_DROITE : dc;
			dc = dc > DIR_GAUCHE ? DIR_GAUCHE : dc;
		}
		__HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_4, dc);
	}
	HAL_GPIO_WritePin(LED2_GPIO_Port, LED2_Pin,0);

}
/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
