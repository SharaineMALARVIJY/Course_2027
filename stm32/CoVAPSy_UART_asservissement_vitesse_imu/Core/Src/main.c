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
#define PROFIL_VALIDITE_MS 700U
#define PROFIL_NOM_MAX 16
#define UART_TRAME_MAX 80
#define COMMANDE_VITESSE_OFFSET 4000
#define COMMANDE_LONGUEUR 10
#define COMMANDE_FILE_TAILLE 8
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
typedef struct {
	char nom[PROFIL_NOM_MAX + 1];
	float kp;
	float ti;
	int32_t centre;
	int32_t offset;
	int32_t gauche;
	int32_t droite;
	uint32_t watchdog_ms;
} Profil;

static Profil profil = {
	.nom = "--CoVAPSy 2026--",
	.kp = 0.050f,
	.ti = 0.4f,
	.centre = 0,
	.offset = -3,
	.gauche = DIR_GAUCHE - DIR_MILIEU,
	.droite = DIR_DROITE - DIR_MILIEU,
	.watchdog_ms = 2000U,
};
static volatile uint8_t reinitialiser_pi;

typedef struct {
	uint8_t octets[UART_TRAME_MAX + 1];
	uint8_t longueur;
	uint32_t reception_ms;
} TrameCommande;

static uint8_t caractere_recu;
static uint8_t reception[UART_TRAME_MAX];
static uint8_t reception_longueur;
static uint8_t reception_rejetee;
static TrameCommande commandes[COMMANDE_FILE_TAILLE];
static volatile uint8_t commande_ecriture;
static volatile uint8_t commande_lecture;
static volatile uint32_t commande_reception_ms;
static volatile uint8_t commande_active;
float vitesse_mesuree_m_s = 0;
float vitesse_consigne_m_s = 0;
static volatile int32_t vitesse_consigne_mm_s;
int32_t vitesse_mesuree_mm_s = 0;
static volatile int32_t direction_consigne_deg;
float echelon_consigne_m_s = 2;
float echelon_commande = 0.0;
float commande;
uint32_t echelon = 0;
uint8_t drapeau;
uint32_t i;
int16_t roll, distance_US=0;
uint8_t temp;
static u8g_t u8g;
uint32_t tensionBatterie;
int8_t esc_state = 0;//état ESC: -2=Freine en Arrière, -1=Reverse, 0=Neutre, 1=Forward, 2=Freine en Avant
int32_t vitesse_signee_mm_s = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
void cmd_vitesse_0_1(float commande_0_1);
static void traiter_commandes_uart(void);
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
	cmd_vitesse_0_1(0);
	HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
	__HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_4, DIR_MILIEU);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4);

	vitesse_consigne_m_s = 0.0;
	direction_consigne_deg = 0;
	buzzer_start();


	bno055_init();
//	uint8_t bno_id = bno055_lecture_8bits(BNO055_CHIP_ID);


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

  HAL_UART_Receive_IT(&huart2, &caractere_recu, 1);
  HAL_TIM_Base_Start_IT(&htim6);
  while (1)
  {
		traiter_commandes_uart();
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
				u8g_DrawStr(&u8g, 0, 12, profil.nom);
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
	if (huart != &huart2 || huart->ErrorCode != HAL_UART_ERROR_NONE)
		return; // Le callback d'erreur réarme la réception.

	if (caractere_recu == '\r') {
		uint8_t suivant = (commande_ecriture + 1U) % COMMANDE_FILE_TAILLE;
		if (!reception_rejetee && reception_longueur != 0 &&
		    suivant != commande_lecture) {
			memcpy(commandes[commande_ecriture].octets, reception, reception_longueur);
			commandes[commande_ecriture].octets[reception_longueur] = 0;
			commandes[commande_ecriture].longueur = reception_longueur;
			commandes[commande_ecriture].reception_ms = HAL_GetTick();
			commande_ecriture = suivant;
		}
		reception_longueur = 0;
		reception_rejetee = 0;
	} else if (reception_longueur < UART_TRAME_MAX) {
		reception[reception_longueur++] = caractere_recu;
	} else {
		reception_rejetee = 1;
	}

	HAL_UART_Receive_IT(huart, &caractere_recu, 1);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
	if (huart == &huart2) {
		reception_rejetee = 1;
		HAL_UART_Receive_IT(huart, &caractere_recu, 1);
	}
}

static int32_t lire_chiffres(const uint8_t *octets, uint8_t longueur)
{
	int32_t valeur = 0;
	for (uint8_t indice = 0; indice < longueur; ++indice) {
		if (octets[indice] < '0' || octets[indice] > '9')
			return -1;
		valeur = 10 * valeur + octets[indice] - '0';
	}
	return valeur;
}

// p,id,kp (millionièmes),ti (microsecondes),centre,offset,gauche,droite,watchdog (ms),nom
static uint8_t lire_champ_profil(char **champ, int32_t *valeur)
{
	char *debut = *champ;
	char *fin = strchr(debut, ',');
	if (fin == NULL)
		return 0;

	uint8_t negatif = *debut == '-';
	debut += negatif;
	if (fin <= debut || fin - debut > 8)
		return 0;
	int32_t nombre = lire_chiffres((const uint8_t *)debut, fin - debut);
	if (nombre < 0)
		return 0;

	*valeur = negatif ? -nombre : nombre;
	*champ = fin + 1;
	return 1;
}

static uint8_t nom_profil_valide(const char *nom)
{
	size_t longueur = strlen(nom);
	if (longueur == 0 || longueur > PROFIL_NOM_MAX)
		return 0;
	for (; *nom != 0; ++nom) {
		if (*nom < ' ' || *nom > '~' || *nom == ',')
			return 0;
	}
	return 1;
}

static void traiter_profil(TrameCommande *trame)
{
	char *champ = (char *)trame->octets + 2;
	int32_t id, kp, ti, centre, offset, gauche, droite, watchdog;
	const char *resultat = "invalide";

	if (!lire_champ_profil(&champ, &id) || id < 1 || id > 99999999)
		return;

	if (HAL_GetTick() - trame->reception_ms >= PROFIL_VALIDITE_MS) {
		resultat = "expire";
	} else if (memchr(trame->octets, 0, trame->longueur) == NULL &&
	    lire_champ_profil(&champ, &kp) && lire_champ_profil(&champ, &ti) &&
	    lire_champ_profil(&champ, &centre) && lire_champ_profil(&champ, &offset) &&
	    lire_champ_profil(&champ, &gauche) && lire_champ_profil(&champ, &droite) &&
	    lire_champ_profil(&champ, &watchdog) && nom_profil_valide(champ) &&
	    kp >= 0 && kp <= 1000000 && ti >= 50000 && ti <= 10000000 &&
	    droite >= DIR_DROITE - DIR_MILIEU && droite < centre &&
	    centre < gauche && gauche <= DIR_GAUCHE - DIR_MILIEU &&
	    offset >= -ANGLE_MAX && offset <= ANGLE_MAX &&
	    watchdog >= 100 && watchdog <= 10000) {
		Profil candidat = {
			.kp = kp / 1000000.0f,
			.ti = ti / 1000000.0f,
			.centre = centre,
			.offset = offset,
			.gauche = gauche,
			.droite = droite,
			.watchdog_ms = watchdog,
		};
		strcpy(candidat.nom, champ);

		uint32_t primask = __get_PRIMASK();
		__disable_irq();
		if (vitesse_mesuree_mm_s == 0 &&
		    __HAL_TIM_GET_COMPARE(&htim1, TIM_CHANNEL_1) == VAR_0 &&
		    (!commande_active || vitesse_consigne_mm_s == 0)) {
			profil = candidat;
			reinitialiser_pi = 1;
			resultat = "ok";
		} else {
			resultat = "mouvement";
		}
		__set_PRIMASK(primask);
	}

	char reponse[32];
	int longueur = snprintf(reponse, sizeof reponse, "p,%ld,%s\r\n", (long)id, resultat);
	HAL_UART_Transmit(&huart2, (uint8_t *)reponse, longueur, 10);
}

static void traiter_commandes_uart(void)
{
	uint8_t fin = commande_ecriture;
	while (commande_lecture != fin) {
		// Copie avant de rendre la case au producteur dans l'interruption.
		uint32_t primask = __get_PRIMASK();
		__disable_irq();
		TrameCommande trame = commandes[commande_lecture];
		commande_lecture = (commande_lecture + 1U) % COMMANDE_FILE_TAILLE;
		__set_PRIMASK(primask);

		if (trame.longueur >= 2 && trame.octets[0] == 'p' && trame.octets[1] == ',') {
			traiter_profil(&trame);
			continue;
		}
		if (trame.longueur != COMMANDE_LONGUEUR ||
		    trame.octets[0] != 'v' || trame.octets[6] != 'd')
			continue;
		int32_t vitesse = lire_chiffres(&trame.octets[1], 5);
		int32_t direction = lire_chiffres(&trame.octets[7], 3);
		if (vitesse < 0 || direction < 0 ||
		    HAL_GetTick() - trame.reception_ms >= profil.watchdog_ms)
			continue;

		__disable_irq();
		vitesse_consigne_mm_s = vitesse - COMMANDE_VITESSE_OFFSET;
		direction_consigne_deg = direction - 90;
		commande_reception_ms = trame.reception_ms;
		commande_active = 1;
		__set_PRIMASK(primask);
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

	if (htim->Instance != TIM6)
		return;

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
	if (commande_active && HAL_GetTick() - commande_reception_ms >= profil.watchdog_ms)
		commande_active = 0;
	int32_t direction_deg = commande_active ? direction_consigne_deg : 0;
	vitesse_consigne_m_s = commande_active ? vitesse_consigne_mm_s / 1000.0f : 0.0f;
	consigne = vitesse_consigne_m_s;

	if (reinitialiser_pi) {
		commande_ancien = 0;
		erreur_ancien = 0;
		reinitialiser_pi = 0;
	}
	float Tesur2Ti = 20e-3f / (2 * profil.ti);
	erreur = consigne - mesure;
	commande = commande_ancien + profil.kp*(1+Tesur2Ti)*erreur + profil.kp*(Tesur2Ti-1)*erreur_ancien;

	if (!commande_active) {
		cmd_vitesse_0_1(0);
		commande = 0;
		erreur = 0;
		drapeau_recule = 0;
		drapeau_recule2 = 0;
		esc_state = 0;
	}
	else if ((consigne<0) && drapeau_recule < 10){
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
			if (direction_deg < -18) direction_deg = -18;
			if (direction_deg > 18) direction_deg = 18;
			AX12_SetGoal(direction_deg);
	}
	if (DIR_TYPE == 'H') {
		if (commande_active)
			direction_deg += profil.offset;
		if (direction_deg < -ANGLE_MAX) direction_deg = -ANGLE_MAX;
		if (direction_deg > ANGLE_MAX) direction_deg = ANGLE_MAX;

		int32_t amplitude = direction_deg <= 0 ?
			profil.centre - profil.droite : profil.gauche - profil.centre;
		int32_t direction_herkulex = profil.centre + direction_deg * amplitude / ANGLE_MAX;
		controlPositionIJOGHerkuleX(MOT1, -(int) direction_herkulex, 0);
	}
	if (DIR_TYPE == 'P') {
		if (direction_deg >= 0)		  // GAUCHE
		{
			dc = DIR_MILIEU	+ (float) direction_deg / ANGLE_MAX * (DIR_GAUCHE - DIR_MILIEU);
		}
		if (direction_deg < 0)		  // DROITE
		{
			dc = DIR_MILIEU	- (float) direction_deg / ANGLE_MAX * (DIR_DROITE - DIR_MILIEU);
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
