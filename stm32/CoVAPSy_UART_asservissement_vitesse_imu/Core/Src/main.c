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
#include "esc.h"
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
#include <math.h>
#include <stdlib.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define DISTANCE_1_TOUR_AXE_TRANSMISSION_MM 79
#define PROFIL_VALIDITE_MS 700U
#define UART_TRAME_MAX 224
#define COMMANDE_VITESSE_OFFSET 4000
#define COMMANDE_LONGUEUR 10
#define COMMANDE_FILE_TAILLE 8
#define AFFICHAGE 1
#define TELEMETRIE_PERIODE_MS 25U // 40 Hz, independamment de la publication ROS.
#define ESC_PWM_MIN_US 1000U
#define ESC_PWM_MAX_US 2000U
#define PROFIL_MICRO 1000000
#define PROFIL_ASSERVISSEMENT_DEFAUT \
	.anticipation_max = 0.04f, .anticipation_facteur = 0.16f, \
	.integrale_max_avant = 1.0f, .integrale_max_arriere = 0.30f, \
	.pwm_min_av_us = VAR_MIN_AV, .pwm_max_av_us = VAR_MAX_AV, \
	.pwm_min_ar_us = VAR_MIN_AR, .pwm_max_ar_us = VAR_MAX_AR, .pwm_seuil_armement_ar_us = 1425, .frein = 1.0f
#define SENS_FOND_IMU_MS 250U
#define FOURCHE_FILTRE_DEFAUT_US 20 // Parasites mesurés à l’arrêt : 3 à 7 µs.
#define FOURCHE_FILTRE_MAX_US 100
#define SENS_REPOS_FOURCHE_US 220000U // Horizon de la telemetrie, distinct de la detection d'arret de TIM6.
#define SENS_FENETRE_DEPART_MS 900U
#define SENS_ECHANTILLON_MAX_MS 60U
#define SENS_BRUIT_ACCEL_M_S2 0.08f
#define SENS_BIAIS_ACCEL_M_S2 0.15f
#define SENS_IMPULSION_MIN_M_S 0.018f
#define SENS_VARIATION_IMU_MIN_M_S 0.004f
#define SENS_VARIATION_FOURCHE_MIN_MM_S 8
#define SENS_GAIN_FOURCHE_DEPART_MM_S 55
#define SENS_IMPULSION_DEPART_MIN_M_S 0.014f
#define SENS_IMPULSION_RECENTE_MIN_M_S 0.008f
#define SENS_IMPULSION_MOTEUR_MIN_M_S 0.055f
#define SENS_RAPPORT_IMU_FOURCHE_MIN 0.50f
#define SENS_COHERENCE_IMU_MIN 0.60f
#define DISTANCE_FRONT_MM_US (DISTANCE_1_TOUR_AXE_TRANSMISSION_MM * 1000000U / 16U)
#define BATTERIE_PERIODE_MS 200U
#define ECRAN_PERIODE_MS 250U
#define IMU_CONFIG_PERIODE_MS 25U
#define IMU_I2C_TIMEOUT_MS 5U
#define IMU_QUATERNION_ECHELLE (1 << 14)
#define IMU_DEMI_RACINE_DEUX_Q14 11585
#define IMU_GYRO_MRAD_S_PAR_POINT (3141.592654f / (180.0f * 16.0f))
#define IMU_YAW_MDEG_PAR_RAD (180000.0f / 3.141592654f)
#define SONAR_ADRESSE (0x70U << 1) // Adresse 7 bits par défaut du SRF10, décalée pour HAL.
#define SONAR_REG_COMMANDE 0U
#define SONAR_REG_DISTANCE 2U
#define SONAR_COMMANDE_CM 0x51U
#define SONAR_SANS_ECHO_CM 1129U
#define SONAR_CONVERSION_MS 66U // 65 ms constructeur, plus un tick de marge.
#define SONAR_PERIODE_MS 100U
#define SONAR_I2C_TIMEOUT_MS 2U
#define ECRAN_I2C_TIMEOUT_MS 18U
#define I2C1_BLOCAGE_MS 25U
#define I2C1_REESSAI_MS 250U
#define I2C1_SCL_PORT GPIOA
#define I2C1_SCL_PIN GPIO_PIN_15
#define I2C1_SDA_PORT GPIOB
#define I2C1_SDA_PIN GPIO_PIN_7
#define IMU_ECHECS_AVANT_RECONFIG 4U
#define UART_TX_TIMEOUT_MS 10U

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

// #defaultsorbonne — profil embarqué aligné sur default_stm32.yaml
#define DIR_TYPE 'H' // HERKULEX
#define MOT1 0xFE
#define DIR_MILIEU 0
#define DIR_GAUCHE 30
#define DIR_DROITE -30
#define DIR_OFFSET_AV_DDEG -25
#define DIR_OFFSET_AR_DDEG -81
#define ANGLE_MAX_GAUCHE_DDEG 250
#define ANGLE_MAX_DROITE_DDEG -250
#define VAR_0 1480
#define VAR_MIN_AV 1545
#define VAR_MAX_AV 1850
#define VAR_MIN_AR 1370
#define VAR_MAX_AR 1065 // Ancienne pleine échelle arrière : 1370 - (1850 - 1545)

//voitureemile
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
// Profil de démarrage utilisé jusqu’à la première configuration acceptée.
// Garder les valeurs alignées sur config/default_stm32.yaml dans low_level.
static Profil profil = {
	.nom = "--Startup 2026--",
	.kp_avant = 0.050f,
	.kp_arriere = 0.050f,
	.ti_avant = 0.400f,
	.ti_arriere = 0.200f,
	.centre = DIR_MILIEU,
	.angle_max_gauche_ddeg = ANGLE_MAX_GAUCHE_DDEG,
	.angle_max_droite_ddeg = ANGLE_MAX_DROITE_DDEG,
	.offset_avant_ddeg = DIR_OFFSET_AV_DDEG,
	.offset_arriere_ddeg = DIR_OFFSET_AR_DDEG,
	.gauche = DIR_GAUCHE,
	.droite = DIR_DROITE,
	.watchdog_ms = 1000U,
	.fourche_filtre_us = FOURCHE_FILTRE_DEFAUT_US,
	.sonar_actif = 0,
	.telemetrie_debug = 0,
	PROFIL_ASSERVISSEMENT_DEFAUT,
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
// L’ISR produit les trames terminées et la boucle principale libère les cases.
static TrameCommande commandes[COMMANDE_FILE_TAILLE];
static volatile uint8_t commande_ecriture;
static volatile uint8_t commande_lecture;
static volatile uint32_t commande_reception_ms;
static volatile uint8_t commande_active;
volatile float vitesse_mesuree_m_s = 0;
volatile float vitesse_consigne_m_s = 0;
static volatile int32_t vitesse_consigne_mm_s;
volatile int32_t vitesse_mesuree_mm_s = 0;
static volatile int32_t direction_consigne_ddeg;
float echelon_consigne_m_s = 2;
float echelon_commande = 0.0;

static volatile uint8_t front_fourche;
static volatile uint32_t dernier_front_fourche_us;
static volatile uint32_t intervalle_fourche_us;
static volatile uint32_t fronts_fourche;
uint32_t i;
uint8_t temp;
static u8g_t u8g;
uint32_t tensionBatterie;
// Mémoriser le dernier sens de traction pour la séquence d’armement de l’ESC.
static int8_t sens_traction;
// Repli télémétrique limité au mouvement en cours, effacé à l’arrêt confirmé.
static volatile int8_t sens_repli_esc;
static volatile uint8_t transition_sens_esc;
static volatile uint8_t reprise_fourche_esc;
static volatile uint32_t premier_front_reprise_esc;
static Esc esc; // Écrit par TIM6, lu sous section critique dans la boucle principale.
static volatile uint8_t direction_prete;
static volatile uint8_t indicateurs_esc;
#ifdef DEBUG
// Lisibles par ST-LINK, sans changer le protocole UART.
static uint8_t commande_a_mesurer;
static volatile uint32_t delai_commandes_ms[3]; // nombre, minimum, maximum
#endif
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

static void traiter_commandes_uart(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

// Conserver la phase des tâches et sauter les créneaux manqués sans rafale.
static uint8_t periode_ecoulee(uint32_t maintenant, uint32_t *precedent, uint32_t periode)
{
	uint32_t ecoule = maintenant - *precedent;
	if (ecoule < periode)
		return 0;
	*precedent += (ecoule / periode) * periode;
	return 1;
}

typedef enum {
	SONAR_INCONNU,
	SONAR_VALIDE,
	SONAR_HORS_PORTEE,
	SONAR_PANNE_I2C
} SonarEtat;

// Conserver la cause d'invalidité observable via SWD, y compris en Release.
static volatile SonarEtat sonar_etat = SONAR_INCONNU;
static uint32_t sonar_distance_mm;
static uint8_t sonar_conversion_en_cours;

static void actualiser_sonar(void)
{
	static uint32_t debut_cycle;
	static uint32_t debut_conversion;
	if (!profil.sonar_actif)
		return;

	uint32_t maintenant = HAL_GetTick();

	if (sonar_conversion_en_cours) {
		// Le SRF10 ne repond pas sur I2C pendant la conversion.
		if (maintenant - debut_conversion < SONAR_CONVERSION_MS)
			return;

		sonar_conversion_en_cours = 0;
		uint8_t donnees[2];
		if (__HAL_I2C_GET_FLAG(&hi2c1, I2C_FLAG_BUSY) ||
		    HAL_I2C_Mem_Read(&hi2c1, SONAR_ADRESSE, SONAR_REG_DISTANCE, I2C_MEMADD_SIZE_8BIT,
		                     donnees, sizeof donnees, SONAR_I2C_TIMEOUT_MS) != HAL_OK) {
			sonar_etat = SONAR_PANNE_I2C;
			return;
		}

		uint16_t distance_cm = ((uint16_t)donnees[0] << 8) | donnees[1];
		sonar_distance_mm = (uint32_t)distance_cm * 10U;
		sonar_etat = distance_cm == 0 || distance_cm >= SONAR_SANS_ECHO_CM ?
		             SONAR_HORS_PORTEE : SONAR_VALIDE;
		return;
	}

	if (maintenant - debut_cycle < SONAR_PERIODE_MS)
		return;

	// Espacer les declenchements et les tentatives apres erreur.
	debut_cycle = maintenant;
	uint8_t commande = SONAR_COMMANDE_CM;
	if (__HAL_I2C_GET_FLAG(&hi2c1, I2C_FLAG_BUSY) ||
	    HAL_I2C_Mem_Write(&hi2c1, SONAR_ADRESSE, SONAR_REG_COMMANDE, I2C_MEMADD_SIZE_8BIT,
	                      &commande, sizeof commande, SONAR_I2C_TIMEOUT_MS) != HAL_OK) {
		sonar_etat = SONAR_PANNE_I2C;
		return;
	}

	debut_conversion = HAL_GetTick();
	sonar_conversion_en_cours = 1;
}

static uint8_t lire_registres_imu(uint8_t registre, uint8_t *donnees, uint16_t longueur)
{
	return !__HAL_I2C_GET_FLAG(&hi2c1, I2C_FLAG_BUSY) &&
	       HAL_I2C_Master_Transmit(&hi2c1, ADRESSE_BNO << 1, &registre, 1, IMU_I2C_TIMEOUT_MS) == HAL_OK &&
	       HAL_I2C_Master_Receive(&hi2c1, ADRESSE_BNO << 1, donnees, longueur,
	                              IMU_I2C_TIMEOUT_MS) == HAL_OK;
}

static void reinitialiser_imu(void)
{
	uint8_t declenchement[] = {0x3F, 32};
	uint8_t etat;
	lire_registres_imu(declenchement[0], &etat, 1);
	HAL_Delay(500);
	HAL_I2C_Master_Transmit(&hi2c1, ADRESSE_BNO << 1, declenchement,
	                        sizeof declenchement, IMU_I2C_TIMEOUT_MS);
	HAL_Delay(2000);
}

static size_t indice_config_imu;

// Reprendre la configuration au prochain créneau si le capteur répond tard au démarrage.
static uint8_t configurer_imu(void)
{
	static uint8_t configuration[][2] = {
		{PAGE_SWAP, 0}, {MODE_REG, 0}, {PAGE_SWAP, 1},
		{ACC_CONF, 0x08}, {GYR_CONF_0, 0x23}, {GYR_CONF_1, 0}, {MAG_CONF, 0x1B},
		{PAGE_SWAP, 0}, {TEMP_SOURCE, 0x01}, {UNIT_SEL, 0x00}, {PWR_MODE, 0x00},
		{MODE_REG, FUSION_MODE},
	};

	// Une transaction par appel, avec un intervalle entre les changements de mode.
	if (indice_config_imu < sizeof configuration / sizeof configuration[0]) {
		if (__HAL_I2C_GET_FLAG(&hi2c1, I2C_FLAG_BUSY))
			return 0;
		if (HAL_I2C_Master_Transmit(&hi2c1, ADRESSE_BNO << 1, configuration[indice_config_imu],
		                            sizeof configuration[indice_config_imu], IMU_I2C_TIMEOUT_MS) == HAL_OK)
			++indice_config_imu;
		else
			indice_config_imu = 0;
		return 0;
	}

	uint8_t mode;
	if (lire_registres_imu(MODE_REG, &mode, 1) && (mode & 0x0F) == FUSION_MODE)
		return 1;
	indice_config_imu = 0;
	return 0;
}

typedef struct {
	int32_t qx, qy, qz, qw; // Q14 : un point vaut 2^-14.
	int16_t gyro_brut; // 16 points par degré/s.
	int32_t accel_x_brut, accel_y_brut; // 100 points par m/s².
} MesureImu;

static int16_t mot_imu(const uint8_t *octets)
{
	return (int16_t)((uint16_t)octets[1] << 8 | octets[0]);
}

static int32_t rotation_q14(int32_t somme)
{
	// Produit en Q28, retour en Q14 avec arrondi symétrique.
	// Le décalage se fait sur une magnitude positive, jamais sur un signé négatif.
	int32_t produit = somme * IMU_DEMI_RACINE_DEUX_Q14;
	uint32_t magnitude = produit < 0 ? -produit : produit;
	int32_t arrondi = (magnitude + (IMU_QUATERNION_ECHELLE >> 1)) >> 14;
	return produit < 0 ? -arrondi : arrondi;
}

static uint8_t lire_imu(MesureImu *mesure)
{
	// 0x18 à 0x2b : gyro Z, Euler, quaternion WXYZ, accélération linéaire X/Y.
	uint8_t donnees[20];
	if (!lire_registres_imu(GYRO_Z_16bits, donnees, sizeof donnees))
		return 0;

	int32_t w = mot_imu(donnees + 8);
	int32_t x = mot_imu(donnees + 10);
	int32_t y = mot_imu(donnees + 12);
	int32_t z = mot_imu(donnees + 14);
	if (!(w || x || y || z))
		return 0;

	// Sorbonne1 : X châssis = Y capteur, Y châssis = -X capteur.
	// Orientation du châssis dans le monde, par composition à droite avec +90° autour de Z.
	mesure->qw = rotation_q14(w - z);
	mesure->qx = rotation_q14(x + y);
	mesure->qy = rotation_q14(y - x);
	mesure->qz = rotation_q14(w + z);
	mesure->gyro_brut = mot_imu(donnees);
	mesure->accel_x_brut = mot_imu(donnees + 18);
	mesure->accel_y_brut = -(int32_t)mot_imu(donnees + 16);
	return 1;
}

typedef struct {
	uint32_t debut_phase, dernier_echantillon, fronts_observes;
	float biais, impulsion, variation_imu, variation_depart, variation_absolue_depart;
	int32_t vitesse_front_precedent, vitesse_premiere_paire;
	int8_t sens, accords;
	uint8_t roulait, imu_precedente_valide, transition_precedente;
} EstimationSens;

static uint8_t actualiser_phase_sens(EstimationSens *estimation, uint32_t maintenant,
                                     uint8_t roule, uint8_t transition_esc)
{
	uint8_t nouveau_depart_esc = !transition_esc && estimation->transition_precedente;
	estimation->transition_precedente = transition_esc;
	if (roule != estimation->roulait || nouveau_depart_esc) {
		estimation->roulait = roule;
		estimation->debut_phase = maintenant;
		if (!roule || nouveau_depart_esc) {
			float biais = estimation->biais;
			*estimation = (EstimationSens){
				.debut_phase = maintenant,
				.dernier_echantillon = maintenant,
				.biais = biais,
				.roulait = roule,
				.transition_precedente = transition_esc,
			};
		}
	}
	return nouveau_depart_esc;
}

static int8_t actualiser_sens(EstimationSens *estimation, uint32_t maintenant,
                              uint32_t fronts, uint8_t roule, int32_t vitesse_front,
                              uint8_t transition_esc, int8_t sens_esc, uint8_t imu_valide, int32_t accel_x_brut)
{
	uint32_t intervalle = maintenant - estimation->dernier_echantillon;
	estimation->dernier_echantillon = maintenant;
	if (actualiser_phase_sens(estimation, maintenant, roule, transition_esc))
		estimation->fronts_observes = fronts;

	// Un sens acquis reste valable jusqu'à l’arrêt optique ou au nouvel engagement de l’ESC.
	if (estimation->sens != 0)
		return estimation->sens;
	if (transition_esc) {
		// Écarter les à-coups de freinage et du passage au neutre.
		estimation->impulsion = 0.0f;
		estimation->variation_imu = 0.0f;
		estimation->variation_depart = 0.0f;
		estimation->variation_absolue_depart = 0.0f;
		estimation->vitesse_premiere_paire = 0;
		estimation->imu_precedente_valide = 0;
		return 0;
	}
	uint32_t duree_phase = maintenant - estimation->debut_phase;
	if (roule && duree_phase >= SENS_FENETRE_DEPART_MS)
		return 0;

	uint8_t intervalle_valide = imu_valide && estimation->imu_precedente_valide &&
	                            intervalle <= SENS_ECHANTILLON_MAX_MS;
	estimation->imu_precedente_valide = imu_valide;
	if (!intervalle_valide) {
		estimation->impulsion = 0.0f;
		estimation->variation_imu = 0.0f;
		estimation->accords = 0;
		estimation->variation_depart = 0.0f;
		estimation->variation_absolue_depart = 0.0f;
		estimation->vitesse_front_precedent = 0;
		estimation->vitesse_premiere_paire = 0;
		return 0;
	}

	float accel = (float)accel_x_brut * 0.01f - estimation->biais;
	// Une impulsion ancienne ne doit pas décider du signe après un nouvel à-coup.
	estimation->impulsion *= 1.0f - 0.004f * intervalle;
	if (!roule && duree_phase >= SENS_FOND_IMU_MS && fabsf(accel) <= SENS_BIAIS_ACCEL_M_S2)
		estimation->biais += accel * 0.0625f;
	if (fabsf(accel) >= SENS_BRUIT_ACCEL_M_S2) {
		float dv = accel * (0.001f * intervalle);
		estimation->impulsion += dv;
		if (roule) {
			estimation->variation_imu += dv;
			if (estimation->vitesse_premiere_paire > 0) {
				estimation->variation_depart += dv;
				estimation->variation_absolue_depart += fabsf(dv);
			}
		}
	}
	if (!roule || fronts == estimation->fronts_observes)
		return 0;

	estimation->fronts_observes = fronts;
	int32_t precedent = estimation->vitesse_front_precedent;
	float variation_imu = estimation->variation_imu;
	estimation->variation_imu = 0.0f;
	estimation->vitesse_front_precedent = vitesse_front;
	if (vitesse_front == 0)
		return 0;
	if (estimation->vitesse_premiere_paire == 0)
		estimation->vitesse_premiere_paire = vitesse_front;

	int32_t variation_fourche = vitesse_front - precedent;
	if (precedent > 0 && labs(variation_fourche) >= SENS_VARIATION_FOURCHE_MIN_MM_S &&
	    fabsf(variation_imu) >= SENS_VARIATION_IMU_MIN_M_S) {
		// Un ralentissement inverse le signe de Δ|v| comme celui de l’accélération.
		estimation->accords += (variation_fourche < 0) == (variation_imu < 0.0f) ? 1 : -1;
	}
	int8_t sens_impulsion = estimation->impulsion < 0.0f ? -1 : 1;
	int8_t candidat = 0;
	if (abs(estimation->accords) >= 2)
		candidat = estimation->accords < 0 ? -1 : 1;
	else if (variation_fourche >= SENS_VARIATION_FOURCHE_MIN_MM_S &&
	         variation_imu * sens_impulsion >= SENS_VARIATION_IMU_MIN_M_S &&
	         fabsf(estimation->impulsion) >= SENS_IMPULSION_MIN_M_S &&
	         estimation->accords == sens_impulsion)
		candidat = sens_impulsion;
	else if (vitesse_front - estimation->vitesse_premiere_paire >= SENS_GAIN_FOURCHE_DEPART_MM_S &&
	         estimation->variation_depart * sens_impulsion >= SENS_IMPULSION_DEPART_MIN_M_S &&
	         fabsf(estimation->impulsion) >= SENS_IMPULSION_RECENTE_MIN_M_S &&
	         estimation->accords * sens_impulsion >= 0)
		// Un départ lent fournit souvent plus d’information sur plusieurs fronts.
		candidat = sens_impulsion;
	if (candidat != 0 && sens_esc != 0) {
		// Des roues hors sol peuvent accélérer avec le châssis immobile.
		// En présence d’un sens moteur, exiger un gain inertiel net et cohérent
		// avec l’augmentation mesurée à la fourche.
		float gain_roues = 0.001f * (vitesse_front - estimation->vitesse_premiere_paire);
		float gain_imu = candidat * estimation->variation_depart;
		if (candidat != sens_esc || gain_imu < SENS_IMPULSION_MOTEUR_MIN_M_S ||
		    gain_imu < SENS_RAPPORT_IMU_FOURCHE_MIN * gain_roues ||
		    gain_imu < SENS_COHERENCE_IMU_MIN * estimation->variation_absolue_depart)
			candidat = 0;
	}
	estimation->sens = candidat;
	return candidat;
}

static int32_t yaw_ecran_mdeg(const MesureImu *imu)
{
	// Les deux arguments ont le même facteur d’échelle ; la norme s’annule.
	float w = imu->qw, x = imu->qx, y = imu->qy, z = imu->qz;
	return lroundf(atan2f(2.0f * (w*z + x*y), w*w + x*x - y*y - z*z)
	               * IMU_YAW_MDEG_PAR_RAD);
}

static void formater_milli(char *texte, size_t taille, const char *label,
                           int32_t valeur, const char *unite)
{
	uint32_t absolu = valeur < 0 ? -(int64_t)valeur : valeur;
	snprintf(texte, taille, "%s%s%u.%03u%s%s", label, valeur < 0 ? "-" : "",
	         (unsigned int)(absolu / 1000), (unsigned int)(absolu % 1000), *unite ? " " : "", unite);
}

// Ordre de défilement Haut/Bas. ECRAN_NOMBRE_VUES ferme la boucle.
typedef enum {
	ECRAN_PRINCIPAL,
	ECRAN_CAPTEURS,
	ECRAN_ASSERVISSEMENT,
	ECRAN_REGLAGES_PI,
	ECRAN_SECURITE,
	ECRAN_DIRECTION,
	ECRAN_NOMBRE_VUES
} VueEcran;

typedef struct {
	int32_t vitesse, magnitude;
	uint32_t distance_mm;
	uint8_t signe_confirme, distance_valide;
} TelemetrieEcran;

static uint8_t preparer_vue_ecran(VueEcran vue, char lignes[5][32],
                                  const TelemetrieEcran *mesure, const MesureImu *imu,
                                  uint8_t imu_valide, uint32_t frequence_uart)
{
	static const char *const noms_esc[] = {
		[ESC_NEUTRE] = "Neutre", [ESC_AVANT] = "Avant", [ESC_FREIN_AVANT] = "Frein",
		[ESC_ARMEMENT_ARRIERE] = "Armement AR", [ESC_ARRIERE] = "Arriere",
		[ESC_INITIALISATION] = "Init", [ESC_DESARMEMENT] = "Desarmement",
		[ESC_FREIN_ARRIERE] = "Frein AR"
	};
	// Figé pour toutes les bandes d’un même rafraîchissement.
	memset(lignes, 0, 5 * sizeof lignes[0]);
	switch (vue) {
	case ECRAN_PRINCIPAL: {
		uint32_t primask = __get_PRIMASK();
		__disable_irq();
		EtatEsc etat = esc.etat;
		__set_PRIMASK(primask);
		snprintf(lignes[0], sizeof lignes[0], "%s", profil.nom);
		formater_milli(lignes[1], sizeof lignes[1], "Vit : ", mesure->vitesse, "m/s");
		formater_milli(lignes[2], sizeof lignes[2], "Cible : ", vitesse_consigne_mm_s * commande_active, "m/s");
		formater_milli(lignes[3], sizeof lignes[3], "Vbat : ", tensionBatterie, "V");
		snprintf(lignes[4], sizeof lignes[4], "ESC : %s", noms_esc[etat]);
		return mesure->signe_confirme ? 0 : 1U << 1;
	}
	case ECRAN_CAPTEURS:
		// 21 colonnes de 6 pixels avec profont12 sur l’écran de 128 pixels.
		if (frequence_uart == UINT32_MAX)
			snprintf(lignes[0], sizeof lignes[0], "%-16s --Hz", "Capteurs");
		else
			snprintf(lignes[0], sizeof lignes[0], "%-16s%3luHz", "Capteurs",
			         (unsigned long)frequence_uart);
		if (profil.sonar_actif)
			formater_milli(lignes[1], sizeof lignes[1], "Sonar : ", mesure->distance_mm, "m");
		else
			snprintf(lignes[1], sizeof lignes[1], "Sonar : disabled");
		formater_milli(lignes[2], sizeof lignes[2], "Yaw : ", yaw_ecran_mdeg(imu), "deg");
		formater_milli(lignes[3], sizeof lignes[3], "Gz : ",
		               lroundf(imu->gyro_brut * IMU_GYRO_MRAD_S_PAR_POINT), "rad/s");
		formater_milli(lignes[4], sizeof lignes[4], "Ax : ", imu->accel_x_brut * 10, "m/s2");
		return (mesure->distance_valide ? 0 : 1U << 1) |
		       (imu_valide ? 0 : (1U << 2) | (1U << 3) | (1U << 4));
	case ECRAN_ASSERVISSEMENT: {
		uint32_t primask = __get_PRIMASK();
		__disable_irq();
		EtatEsc etat = esc.etat;
		float sortie = esc.q, integrale = esc.integrale;
		uint32_t pwm = __HAL_TIM_GET_COMPARE(&htim1, TIM_CHANNEL_1);
		float erreur = esc.cible - esc.vitesse;
		__set_PRIMASK(primask);
		snprintf(lignes[0], sizeof lignes[0], "Asservissement");
		snprintf(lignes[1], sizeof lignes[1], "Etat: %s", noms_esc[etat]);
		long commande_centiemes = lroundf(fabsf(sortie) * 100.0f);
		snprintf(lignes[2], sizeof lignes[2], "Cmd=%s%ld.%02ld %luus",
		         sortie < 0.0f ? "-" : "", commande_centiemes / 100, commande_centiemes % 100,
		         (unsigned long)pwm);
		if (etat != ESC_AVANT && etat != ESC_ARRIERE &&
		    etat != ESC_FREIN_AVANT && etat != ESC_FREIN_ARRIERE) {
			snprintf(lignes[3], sizeof lignes[3], "Err: PI inactif");
			snprintf(lignes[4], sizeof lignes[4], "I/borne: PI inactif");
			break;
		}
		int arriere = etat == ESC_ARRIERE || etat == ESC_FREIN_ARRIERE;
		float borne_i = arriere ? profil.integrale_max_arriere : profil.integrale_max_avant;
		formater_milli(lignes[3], sizeof lignes[3], "Err: ", lroundf(erreur * 1000.0f), "m/s");
		formater_milli(lignes[4], sizeof lignes[4], "I/borne: ", lroundf(integrale * 1000.0f), "");
		size_t longueur_i = strlen(lignes[4]);
		formater_milli(lignes[4] + longueur_i, sizeof lignes[4] - longueur_i, "/",
		               lroundf(borne_i * 1000.0f), "");
		break;
	}
	case ECRAN_REGLAGES_PI: {
		snprintf(lignes[0], sizeof lignes[0], "Gains    AV     AR");
		unsigned long kp_av = lroundf(profil.kp_avant * 1000.0f);
		unsigned long kp_ar = lroundf(profil.kp_arriere * 1000.0f);
		unsigned long ti_av = lroundf(profil.ti_avant * 1000.0f);
		snprintf(lignes[1], sizeof lignes[1], "Kp   %2lu.%03lu %2lu.%03lu",
		         kp_av / 1000, kp_av % 1000, kp_ar / 1000, kp_ar % 1000);
		if (profil.ti_arriere > 10.0f) {
			// Seules les anciennes trames avec multiplicateur peuvent dépasser 10 s.
			snprintf(lignes[2], sizeof lignes[2], "Ti s %2lu.%03lu    >10",
			         ti_av / 1000, ti_av % 1000);
		} else {
			unsigned long ti_ar = lroundf(profil.ti_arriere * 1000.0f);
			snprintf(lignes[2], sizeof lignes[2], "Ti s %2lu.%03lu %2lu.%03lu",
			         ti_av / 1000, ti_av % 1000, ti_ar / 1000, ti_ar % 1000);
		}
		formater_milli(lignes[3], sizeof lignes[3], "Ant. max: ", lroundf(profil.anticipation_max * 1000.0f), "");
		formater_milli(lignes[4], sizeof lignes[4], "Ant. facteur: ",
		               lroundf(profil.anticipation_facteur * 1000.0f), "");
		break;
	}
	case ECRAN_SECURITE:
		snprintf(lignes[0], sizeof lignes[0], "ESC / Securite");
		snprintf(lignes[1], sizeof lignes[1], "Watchdog: %lu ms", (unsigned long)profil.watchdog_ms);
		formater_milli(lignes[2], sizeof lignes[2], "K frein: ", lroundf(profil.frein * 1000.0f), "");
		snprintf(lignes[3], sizeof lignes[3], "Frein min: %u ms", ESC_FREIN_MIN_MS);
		snprintf(lignes[4], sizeof lignes[4], "Filtre fourche: %ldus", (long)profil.fourche_filtre_us);
		break;
	case ECRAN_DIRECTION:
		snprintf(lignes[0], sizeof lignes[0], "Direction");
		long avant = profil.offset_avant_ddeg, arriere = profil.offset_arriere_ddeg;
		snprintf(lignes[1], sizeof lignes[1], "Offset AV: %s%ld.%ld deg",
		         avant < 0 ? "-" : "", labs(avant) / 10, labs(avant) % 10);
		snprintf(lignes[2], sizeof lignes[2], "Offset AR: %s%ld.%ld deg",
		         arriere < 0 ? "-" : "", labs(arriere) / 10, labs(arriere) % 10);
		snprintf(lignes[3], sizeof lignes[3], "Gauche : %ld deg", (long)profil.gauche);
		snprintf(lignes[4], sizeof lignes[4], "Droite : %ld deg", (long)profil.droite);
		break;
	case ECRAN_NOMBRE_VUES:
		break;
	}
	return 0;
}

// Interrompre le rafraîchissement courant au premier échec I²C.
static uint8_t ecran_erreur;

static uint8_t ecran_i2c(u8g_t *ecran, uint8_t message, uint8_t valeur, void *donnees)
{
	static uint8_t controle;
	uint8_t longueur = valeur;
	(void)ecran;
	switch (message) {
	case U8G_COM_MSG_INIT:
		u8g_MicroDelay();
		return 1;
	case U8G_COM_MSG_ADDRESS:
		controle = valeur == 0 ? 0 : 0x40;
		u8g_10MicroDelay();
		return 1;
	case U8G_COM_MSG_WRITE_BYTE:
		donnees = &valeur;
		longueur = 1;
		break;
	case U8G_COM_MSG_WRITE_SEQ:
	case U8G_COM_MSG_WRITE_SEQ_P:
		break;
	default:
		return 1;
	}
	if (!ecran_erreur && (__HAL_I2C_GET_FLAG(&hi2c1, I2C_FLAG_BUSY) ||
	    HAL_I2C_Mem_Write(&hi2c1, ADDRESS_TF051 << 1, controle, I2C_MEMADD_SIZE_8BIT,
	                      donnees, longueur, ECRAN_I2C_TIMEOUT_MS) != HAL_OK))
		ecran_erreur = 1;
	return !ecran_erreur;
}

// TIM2 compte en microsecondes. Les interruptions restent actives pendant les impulsions.
static void delai_bus_i2c(void)
{
	uint32_t debut = __HAL_TIM_GET_COUNTER(&htim2);
	while (__HAL_TIM_GET_COUNTER(&htim2) - debut < 5U) {
	}
}

static uint8_t lignes_i2c_libres(void)
{
	return HAL_GPIO_ReadPin(I2C1_SCL_PORT, I2C1_SCL_PIN) == GPIO_PIN_SET &&
	       HAL_GPIO_ReadPin(I2C1_SDA_PORT, I2C1_SDA_PIN) == GPIO_PIN_SET;
}

// Bus clear UM10204 §3.16, puis restauration du contrôleur et des filtres CubeMX.
static uint8_t recuperer_bus_i2c(void)
{
	HAL_I2C_DeInit(&hi2c1);
	__HAL_RCC_I2C1_FORCE_RESET();
	__HAL_RCC_I2C1_RELEASE_RESET();

	// Précharger l'état relâché avant de passer les broches en sortie drain ouvert.
	HAL_GPIO_WritePin(I2C1_SCL_PORT, I2C1_SCL_PIN, GPIO_PIN_SET);
	HAL_GPIO_WritePin(I2C1_SDA_PORT, I2C1_SDA_PIN, GPIO_PIN_SET);
	GPIO_InitTypeDef gpio = {
		.Mode = GPIO_MODE_OUTPUT_OD,
		.Pull = GPIO_NOPULL,
		.Speed = GPIO_SPEED_FREQ_LOW,
		.Pin = I2C1_SCL_PIN,
	};
	HAL_GPIO_Init(I2C1_SCL_PORT, &gpio);
	gpio.Pin = I2C1_SDA_PIN;
	HAL_GPIO_Init(I2C1_SDA_PORT, &gpio);
	delai_bus_i2c();

	uint8_t impulsions = 0;
	for (; impulsions < 9U &&
	       HAL_GPIO_ReadPin(I2C1_SCL_PORT, I2C1_SCL_PIN) == GPIO_PIN_SET &&
	       HAL_GPIO_ReadPin(I2C1_SDA_PORT, I2C1_SDA_PIN) == GPIO_PIN_RESET; ++impulsions) {
		HAL_GPIO_WritePin(I2C1_SCL_PORT, I2C1_SCL_PIN, GPIO_PIN_RESET);
		delai_bus_i2c();
		HAL_GPIO_WritePin(I2C1_SCL_PORT, I2C1_SCL_PIN, GPIO_PIN_SET);
		delai_bus_i2c();
	}
	if (impulsions && lignes_i2c_libres()) {
		// Émettre STOP uniquement si l’esclave a déjà relâché les lignes.
		HAL_GPIO_WritePin(I2C1_SCL_PORT, I2C1_SCL_PIN, GPIO_PIN_RESET);
		HAL_GPIO_WritePin(I2C1_SDA_PORT, I2C1_SDA_PIN, GPIO_PIN_RESET);
		delai_bus_i2c();
		HAL_GPIO_WritePin(I2C1_SCL_PORT, I2C1_SCL_PIN, GPIO_PIN_SET);
		delai_bus_i2c();
		HAL_GPIO_WritePin(I2C1_SDA_PORT, I2C1_SDA_PIN, GPIO_PIN_SET);
		delai_bus_i2c();
	}

	return HAL_I2C_Init(&hi2c1) == HAL_OK &&
	       HAL_I2CEx_ConfigAnalogFilter(&hi2c1, I2C_ANALOGFILTER_ENABLE) == HAL_OK &&
	       HAL_I2CEx_ConfigDigitalFilter(&hi2c1, 0) == HAL_OK;
}

static uint8_t surveiller_bus_i2c(uint32_t maintenant)
{
	static uint32_t debut_blocage;
	static uint8_t bloque;
	static uint8_t reinit_requise;
	if (!reinit_requise && lignes_i2c_libres() && !__HAL_I2C_GET_FLAG(&hi2c1, I2C_FLAG_BUSY)) {
		bloque = 0;
		return 0;
	}
	if (!bloque) {
		bloque = 1;
		debut_blocage = maintenant;
		return 0;
	}
	if (maintenant - debut_blocage < (reinit_requise ? I2C1_REESSAI_MS : I2C1_BLOCAGE_MS))
		return 0;

	reinit_requise = !recuperer_bus_i2c() || !lignes_i2c_libres() ||
	                  __HAL_I2C_GET_FLAG(&hi2c1, I2C_FLAG_BUSY);
	debut_blocage = HAL_GetTick();
	return 1;
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */
	uint8_t data_T_on[2],data_ACK[2];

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
	// Mesurer la durée basse avant de retenir un front de la fourche.
	__HAL_TIM_SET_CAPTUREPOLARITY(&htim2, TIM_CHANNEL_1, TIM_INPUTCHANNELPOLARITY_BOTHEDGE);
	HAL_TIM_IC_Start_IT(&htim2, TIM_CHANNEL_1);
	__HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, VAR_0);
	HAL_TIM_GenerateEvent(&htim1, TIM_EVENTSOURCE_UPDATE);
	HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
	esc.debut_ms = HAL_GetTick();
	__HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_4, DIR_MILIEU);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4);

	vitesse_consigne_m_s = 0.0;
	direction_consigne_ddeg = 0;
	// Compter le neutre dès le premier PWM, pendant le démarrage de l’IMU.
	HAL_TIM_Base_Start_IT(&htim6);
	buzzer_start();


	reinitialiser_imu();
	if (AFFICHAGE) {
		u8g_InitComFn(&u8g, &u8g_dev_sh1106_128x64_i2c, ecran_i2c);
		u8g_Begin(&u8g);
	}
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
#ifdef DEBUG
  HAL_DBGMCU_EnableDBGSleepMode();
#endif
  HAL_UART_Receive_IT(&huart2, &caractere_recu, 1);
  direction_prete = 1;
  uint32_t debut = HAL_GetTick();
  uint32_t derniere_config_imu = debut - IMU_CONFIG_PERIODE_MS;
  uint32_t derniere_batterie = debut - BATTERIE_PERIODE_MS;
  uint32_t derniere_telemetrie = debut - TELEMETRIE_PERIODE_MS;
  uint32_t dernier_affichage = debut - ECRAN_PERIODE_MS;
  MesureImu imu = {.qw = IMU_QUATERNION_ECHELLE};
  uint8_t imu_valide = 0;
  TelemetrieEcran telemetrie = {.signe_confirme = 1};
  EstimationSens estimation = {.debut_phase = debut, .dernier_echantillon = debut};
  char lignes_ecran[5][32];
  uint8_t page_ecran = 0;
  uint8_t lignes_invalides = 0;
  uint8_t vue_a_rafraichir = 1;
  VueEcran vue_ecran = ECRAN_PRINCIPAL;
  uint32_t debut_frequence_uart = debut;
  uint32_t trames_uart = 0;
  uint32_t frequence_uart = UINT32_MAX;
  GPIO_PinState haut_precedent = HAL_GPIO_ReadPin(BP1_GPIO_Port, BP1_Pin);
  GPIO_PinState bas_precedent = HAL_GPIO_ReadPin(BP2_GPIO_Port, BP2_Pin);
  uint8_t imu_pret = 0;
  uint8_t echecs_imu = 0;
  uint8_t ecran_a_initialiser = AFFICHAGE && ecran_erreur;

  while (1)
  {
		traiter_commandes_uart();
		uint32_t maintenant = HAL_GetTick();
		if (surveiller_bus_i2c(maintenant)) {
			imu_pret = 0;
			imu_valide = 0;
			echecs_imu = 0;
			indice_config_imu = 0;
			sonar_conversion_en_cours = 0;
			sonar_etat = SONAR_INCONNU;
			page_ecran = 0;
			ecran_a_initialiser = AFFICHAGE;
			vue_a_rafraichir = 1;
		}

		if (periode_ecoulee(maintenant, &derniere_batterie, BATTERIE_PERIODE_MS) &&
		    HAL_ADC_Start(&hadc2) == HAL_OK) {
			if (HAL_ADC_PollForConversion(&hadc2, 1) == HAL_OK)
				tensionBatterie = (uint32_t)(HAL_ADC_GetValue(&hadc2) * 2.53);
			HAL_ADC_Stop(&hadc2);
		}

		uint8_t envoyer_telemetrie = periode_ecoulee(maintenant, &derniere_telemetrie, TELEMETRIE_PERIODE_MS);
		if (envoyer_telemetrie) {
			// Conserver la dernière mesure si cette lecture échoue et signaler son invalidité.
			imu_valide = imu_pret && lire_imu(&imu);
			if (imu_valide) {
				echecs_imu = 0;
			} else if (imu_pret && ++echecs_imu >= IMU_ECHECS_AVANT_RECONFIG) {
				imu_pret = 0;
				echecs_imu = 0;
				indice_config_imu = 0;
			}
			// Capturer ensemble la magnitude et les événements de la fourche.
			uint32_t primask = __get_PRIMASK();
			__disable_irq();
			int32_t magnitude = vitesse_mesuree_mm_s;
			uint32_t fronts = fronts_fourche;
			uint32_t intervalle_front = intervalle_fourche_us;
			uint32_t age_front = __HAL_TIM_GET_COUNTER(&htim2) - dernier_front_fourche_us;
			int8_t sens_esc = sens_repli_esc;
			uint8_t transition_esc = transition_sens_esc;
			// Instantané cohérent du dernier cycle de propulsion.
			Esc diagnostic = esc;
			unsigned flags = indicateurs_esc;
			// Les deux fronts doivent appartenir au nouvel engagement ESC.
			uint8_t nouvelle_paire = !reprise_fourche_esc ||
			                         fronts - premier_front_reprise_esc >= 2U;
			__set_PRIMASK(primask);
			// La fourche peut rester muette plus de 60 ms pendant une poussée lente.
			uint8_t arret_fourche = fronts == 0 || age_front >= SENS_REPOS_FOURCHE_US;
			uint8_t roule = nouvelle_paire && !arret_fourche;
			int32_t vitesse_front = roule && intervalle_front ? DISTANCE_FRONT_MM_US / intervalle_front : 0;
			// Après une inversion, aucune paire n'est encore exploitable dans le nouveau sens.
			if (!roule)
				magnitude = 0;
			if (roule && magnitude == 0 && intervalle_front != 0) {
				// À basse vitesse, déduire la magnitude de la dernière paire et borner
				// son maintien par le temps écoulé depuis le dernier front.
				uint32_t periode = intervalle_front > age_front ? intervalle_front : age_front;
				magnitude = DISTANCE_FRONT_MM_US / periode;
			}
			int8_t sens = actualiser_sens(&estimation, HAL_GetTick(), fronts, roule, vitesse_front,
			                              transition_esc, sens_esc, imu_valide, imu.accel_x_brut);
			// Le repli donne un signe utilisable sans le déclarer confirmé par la mesure.
			int8_t sens_publie = sens != 0 ? sens : sens_esc;
			telemetrie = (TelemetrieEcran){
				.vitesse = sens_publie < 0 ? -magnitude : magnitude,
				.magnitude = magnitude,
				.distance_mm = sonar_distance_mm,
				// Un zéro faute de paire fraîche n’équivaut pas à un arrêt confirmé.
				.signe_confirme = arret_fourche || (roule && sens != 0),
				.distance_valide = profil.sonar_actif && sonar_etat == SONAR_VALIDE,
			};
			// L’IRQ possède ce tampon jusqu’à la fin du TX. Une nouvelle trame
			// ne peut l’écraser qu’après la fin ou l’abandon du transfert précédent.
			static char trame[224];
			if (huart2.gState != HAL_UART_STATE_READY)
				HAL_UART_AbortTransmit(&huart2); // La trame précédente avait un créneau entier.
			int longueur = snprintf(trame, sizeof trame,
			                        "t,%ld,%lu,%ld,%ld,%ld,%ld,%d,%ld,%ld,%u,%lu,%u,%u\r\n",
			                        (long)telemetrie.vitesse, (unsigned long)tensionBatterie,
			                        (long)imu.qx, (long)imu.qy, (long)imu.qz, (long)imu.qw,
			                        (int)imu.gyro_brut,
			                        (long)imu.accel_x_brut, (long)imu.accel_y_brut,
			                        (unsigned int)imu_valide, (unsigned long)telemetrie.distance_mm,
			                        (unsigned int)telemetrie.distance_valide,
			                        (unsigned int)telemetrie.signe_confirme);
			if (longueur >= 2 && longueur < (int)sizeof trame) {
				if (profil.telemetrie_debug) {
					// Remplacer le CRLF par le suffixe de diagnostic et son CRLF.
					longueur -= 2;
					int suffixe = snprintf(trame + longueur, sizeof trame - longueur,
					                       ",%u,%ld,%ld,%ld,%ld,%ld,%u,%u,%u,%u\r\n",
					       (unsigned)diagnostic.etat, lroundf(diagnostic.q * 1000),
					       lroundf(diagnostic.integrale * 1000), lroundf(diagnostic.u * 1000),
					       lroundf(diagnostic.cible * 1000), lroundf(diagnostic.vitesse * 1000),
					       (unsigned)diagnostic.pwm_us, flags,
					       (unsigned)diagnostic.frein_ms, (unsigned)diagnostic.neutre_ms);
					longueur = suffixe > 0 ? longueur + suffixe : 0;
				}
				if (longueur > 0 && longueur < (int)sizeof trame &&
				    HAL_UART_Transmit_IT(&huart2, (uint8_t *)trame, longueur) == HAL_OK &&
				    AFFICHAGE && vue_ecran == ECRAN_CAPTEURS)
					++trames_uart;
			}
		}

		if (!imu_pret && maintenant - derniere_config_imu >= IMU_CONFIG_PERIODE_MS) {
			imu_pret = configurer_imu();
			derniere_config_imu = HAL_GetTick();
		}

		if (AFFICHAGE) {
			// BP1 (Haut) et BP2 (Bas) sont actifs à l’état bas.
			GPIO_PinState haut = HAL_GPIO_ReadPin(BP1_GPIO_Port, BP1_Pin);
			GPIO_PinState bas = HAL_GPIO_ReadPin(BP2_GPIO_Port, BP2_Pin);
			uint8_t appui_haut = haut == GPIO_PIN_RESET && haut_precedent == GPIO_PIN_SET;
			uint8_t appui_bas = bas == GPIO_PIN_RESET && bas_precedent == GPIO_PIN_SET;
			haut_precedent = haut;
			bas_precedent = bas;
			// Deux appuis simultanés laissent la vue courante en place.
			if (appui_haut != appui_bas) {
				vue_ecran = (vue_ecran + ECRAN_NOMBRE_VUES + appui_bas - appui_haut)
				             % ECRAN_NOMBRE_VUES;
				vue_a_rafraichir = 1;
				page_ecran = 0; // Repartir de la première bande de la nouvelle vue.
				if (vue_ecran == ECRAN_CAPTEURS) {
					debut_frequence_uart = maintenant;
					trames_uart = 0;
					frequence_uart = UINT32_MAX;
				}
			}

			// Une bande après chaque trame pour laisser le prochain créneau à la télémétrie.
			if (envoyer_telemetrie) {
				// Calculer la cadence UART une fois par seconde sur la page Capteurs.
				uint32_t duree = maintenant - debut_frequence_uart;
				if (vue_ecran == ECRAN_CAPTEURS && duree >= 1000U) {
					frequence_uart = (1000U * trames_uart + duree / 2U) / duree;
					debut_frequence_uart = maintenant;
					trames_uart = 0;
				}
				if (ecran_a_initialiser && maintenant - dernier_affichage >= ECRAN_PERIODE_MS &&
				    lignes_i2c_libres() &&
				    !__HAL_I2C_GET_FLAG(&hi2c1, I2C_FLAG_BUSY)) {
					ecran_erreur = 0;
					ecran_a_initialiser = !u8g_Begin(&u8g) || ecran_erreur;
					dernier_affichage = maintenant;
				}
				if (!ecran_a_initialiser && !page_ecran && (vue_a_rafraichir ||
				    maintenant - dernier_affichage >= ECRAN_PERIODE_MS)) {
					lignes_invalides = preparer_vue_ecran(vue_ecran, lignes_ecran,
					                                      &telemetrie, &imu, imu_valide, frequence_uart);
					dernier_affichage = maintenant;
					vue_a_rafraichir = 0;
					ecran_erreur = 0;
					u8g_FirstPage(&u8g);
					page_ecran = 1;
				}
				if (page_ecran) {
					u8g_SetFont(&u8g, u8g_font_profont12);
					for (uint8_t ligne = 0; ligne < 5; ++ligne) {
						uint8_t y = 12 * (ligne + 1);
						if (lignes_ecran[ligne][0])
							u8g_DrawStr(&u8g, 0, y, lignes_ecran[ligne]);
						if (lignes_invalides & (1U << ligne)) {
							uint8_t x = u8g_GetWidth(&u8g) - u8g_GetStrWidth(&u8g, "x");
							u8g_DrawStr(&u8g, x, y, "x");
						}
					}
					page_ecran = u8g_NextPage(&u8g) && !ecran_erreur;
				}
			}
		}

		actualiser_sonar();
		__WFI();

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



// Assembler les octets jusqu’au CR. Après débordement, rejeter la ligne entière.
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

// p,id,kp (millionièmes),ti (microsecondes),centre,offset_avant,gauche,droite,watchdog (ms),nom
static uint8_t lire_champ_profil(char **champ, int32_t *valeur)
{
	char *debut = *champ;
	char *fin = strchr(debut, ',');
	if (fin == NULL)
		fin = debut + strlen(debut);

	uint8_t negatif = *debut == '-';
	debut += negatif;
	if (fin <= debut || fin - debut > 8)
		return 0;
	int32_t nombre = lire_chiffres((const uint8_t *)debut, fin - debut);
	if (nombre < 0)
		return 0;

	*valeur = negatif ? -nombre : nombre;
	*champ = *fin == ',' ? fin + 1 : fin;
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

// Le coefficient positif et les seuils requièrent un profil pwm3.
static uint8_t lire_options_profil(char *nom, Profil *candidat)
{
	char *champ = strchr(nom, ',');
	if (champ == NULL)
		return 0;
	*champ++ = '\0';
	size_t longueur = strlen(champ);
	if (!nom_profil_valide(nom) || longueur == 0 || champ[longueur - 1] == ',')
		return 0;
	int32_t sonar;
	if (!lire_champ_profil(&champ, &sonar) || sonar < 0 || sonar > 1)
		return 0;
	candidat->sonar_actif = sonar;

	int32_t gain, anticipation_max, anticipation_facteur, integrale_av, integrale_ar;
	// Les deux anciens champs de limite de traction restent réservés sur l'UART.
	int32_t reserve_av, reserve_ar, frein;
	if (!lire_champ_profil(&champ, &gain) || !lire_champ_profil(&champ, &anticipation_max) ||
	    !lire_champ_profil(&champ, &anticipation_facteur) ||
	    !lire_champ_profil(&champ, &integrale_av) || !lire_champ_profil(&champ, &integrale_ar) ||
	    !lire_champ_profil(&champ, &reserve_av) || !lire_champ_profil(&champ, &reserve_ar) ||
	    !lire_champ_profil(&champ, &frein))
		return 0;
	if (gain <= 0 || anticipation_facteur < 0 || anticipation_max < 0 || anticipation_max > PROFIL_MICRO ||
	    integrale_av < 0 || integrale_av > PROFIL_MICRO || integrale_ar < 0 || integrale_ar > PROFIL_MICRO ||
	    reserve_av < 0 || reserve_av > PROFIL_MICRO || reserve_ar < 0 || reserve_ar > PROFIL_MICRO ||
	    frein <= 0 || frein > 5 * PROFIL_MICRO)
		return 0;

	{
		int32_t offset_arriere_deg;
		if (!lire_champ_profil(&champ, &offset_arriere_deg) ||
		    offset_arriere_deg < -25 || offset_arriere_deg > 25)
			return 0;
		candidat->offset_arriere_ddeg = offset_arriere_deg * 10;
	}
	if (*champ != '\0' &&
	    (!lire_champ_profil(&champ, &candidat->fourche_filtre_us) ||
	     candidat->fourche_filtre_us < 1 || candidat->fourche_filtre_us > FOURCHE_FILTRE_MAX_US))
		return 0;

	{
		if (strncmp(champ, "pwm3,", 5) != 0)
			return 0;
		champ += 5;
		if (!lire_champ_profil(&champ, &candidat->pwm_min_av_us) ||
		    !lire_champ_profil(&champ, &candidat->pwm_max_av_us) ||
		    !lire_champ_profil(&champ, &candidat->pwm_min_ar_us) ||
		    !lire_champ_profil(&champ, &candidat->pwm_max_ar_us) ||
		    !lire_champ_profil(&champ, &candidat->pwm_seuil_armement_ar_us) ||
		    candidat->pwm_seuil_armement_ar_us < candidat->pwm_min_ar_us ||
		    candidat->pwm_seuil_armement_ar_us > ESC_SEUIL_ARMEMENT_MAX_US ||
		    candidat->pwm_max_ar_us < (int32_t)ESC_PWM_MIN_US ||
		    candidat->pwm_max_ar_us >= candidat->pwm_min_ar_us ||
		    candidat->pwm_min_ar_us >= VAR_0 || candidat->pwm_min_av_us <= VAR_0 ||
		    candidat->pwm_min_av_us >= candidat->pwm_max_av_us ||
		    candidat->pwm_max_av_us > (int32_t)ESC_PWM_MAX_US)
			return 0;
	}

	// Le profil pwm3 doit être complet avant application, y compris les gains.
	int32_t debug, kp_arriere, ti_arriere, gauche, droite;
	if (!lire_champ_profil(&champ, &candidat->offset_avant_ddeg) ||
	    !lire_champ_profil(&champ, &candidat->offset_arriere_ddeg) ||
	    !lire_champ_profil(&champ, &debug) ||
	    !lire_champ_profil(&champ, &kp_arriere) || !lire_champ_profil(&champ, &ti_arriere) ||
	    !lire_champ_profil(&champ, &gauche) || !lire_champ_profil(&champ, &droite) ||
	    *champ != '\0' || debug < 0 || debug > 1 ||
	    candidat->offset_avant_ddeg < -250 || candidat->offset_avant_ddeg > 250 ||
	    candidat->offset_arriere_ddeg < -250 || candidat->offset_arriere_ddeg > 250 ||
	    kp_arriere < 0 || kp_arriere > PROFIL_MICRO ||
	    ti_arriere < 50000 || ti_arriere > 10000000 ||
	    candidat->kp_avant < 0.0f || candidat->kp_avant > 1.0f ||
	    candidat->ti_avant < 0.05f || candidat->ti_avant > 10.0f ||
	    gauche < 1 || gauche > 900 || droite > -1 || droite < -900)
		return 0;
	candidat->telemetrie_debug = debug;
	candidat->angle_max_gauche_ddeg = gauche;
	candidat->angle_max_droite_ddeg = droite;
	candidat->kp_arriere = kp_arriere / (float)PROFIL_MICRO;
	candidat->ti_arriere = ti_arriere / (float)PROFIL_MICRO;
	candidat->anticipation_max = anticipation_max / (float)PROFIL_MICRO;
	candidat->anticipation_facteur = anticipation_facteur / (float)PROFIL_MICRO;
	candidat->integrale_max_avant = integrale_av / (float)PROFIL_MICRO;
	candidat->integrale_max_arriere = integrale_ar / (float)PROFIL_MICRO;
	candidat->frein = frein / (float)PROFIL_MICRO;
	return 1;
}

// Vérifier le format puis appliquer le profil entier avant d’envoyer sa confirmation.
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
	    lire_champ_profil(&champ, &watchdog) &&
	    ti > 0 && watchdog >= 100 && watchdog <= 10000 && offset >= -25 && offset <= 25) {
		Profil candidat = {
			.kp_avant = kp / (float)PROFIL_MICRO,
			.kp_arriere = kp / (float)PROFIL_MICRO,
			.ti_avant = ti / (float)PROFIL_MICRO,
			.ti_arriere = ti / (2.0f * PROFIL_MICRO),
			.centre = centre,
			.angle_max_gauche_ddeg = ANGLE_MAX_GAUCHE_DDEG,
			.angle_max_droite_ddeg = ANGLE_MAX_DROITE_DDEG,
			.offset_avant_ddeg = offset * 10,
			.offset_arriere_ddeg = offset * 10,
			.gauche = gauche,
			.droite = droite,
			.watchdog_ms = watchdog,
			.fourche_filtre_us = FOURCHE_FILTRE_DEFAUT_US,
			PROFIL_ASSERVISSEMENT_DEFAUT,
		};
		if (!lire_options_profil(champ, &candidat) ||
		    candidat.centre <= candidat.droite || candidat.centre >= candidat.gauche ||
		    candidat.droite < -30 || candidat.gauche > 30 ||
		    candidat.angle_max_gauche_ddeg + candidat.offset_avant_ddeg <= 0 ||
		    candidat.angle_max_gauche_ddeg + candidat.offset_arriere_ddeg <= 0 ||
		    candidat.angle_max_droite_ddeg + candidat.offset_avant_ddeg >= 0 ||
		    candidat.angle_max_droite_ddeg + candidat.offset_arriere_ddeg >= 0)
			goto repondre;
		strcpy(candidat.nom, champ);

		uint32_t primask = __get_PRIMASK();
		__disable_irq();
		if ((esc.etat == ESC_NEUTRE || esc.etat == ESC_INITIALISATION) &&
		    vitesse_mesuree_mm_s == 0 &&
		    __HAL_TIM_GET_COMPARE(&htim1, TIM_CHANNEL_1) == VAR_0 &&
		    (!commande_active || vitesse_consigne_mm_s == 0)) {
			profil = candidat;
			if (!profil.sonar_actif) {
				sonar_conversion_en_cours = 0;
				sonar_etat = SONAR_INCONNU;
			}
			reinitialiser_pi = 1;
			resultat = "ok";
		} else {
			resultat = "mouvement";
		}
		__set_PRIMASK(primask);
	}

repondre:;
	char reponse[32];
	int longueur = snprintf(reponse, sizeof reponse, "p,%ld,%s\r\n", (long)id, resultat);
	// Les réponses de profil partagent USART2 avec la télémétrie.
	uint32_t attente = HAL_GetTick();
	while (huart2.gState != HAL_UART_STATE_READY) {
		if (HAL_GetTick() - attente >= UART_TX_TIMEOUT_MS) {
			HAL_UART_AbortTransmit(&huart2);
			break;
		}
		__WFI();
	}
	HAL_UART_Transmit(&huart2, (uint8_t *)reponse, longueur, UART_TX_TIMEOUT_MS);
}

static void traiter_commandes_uart(void)
{
	uint8_t fin = commande_ecriture;
	while (commande_lecture != fin) {
		// Copier la trame utile et son NUL avant de rendre la case à l'ISR.
		// Une consigne de conduite est bien plus courte qu'un profil complet.
		uint32_t primask = __get_PRIMASK();
		__disable_irq();
		const TrameCommande *source = &commandes[commande_lecture];
		TrameCommande trame;
		trame.longueur = source->longueur;
		trame.reception_ms = source->reception_ms;
		memcpy(trame.octets, source->octets, trame.longueur + 1U);
		commande_lecture = (commande_lecture + 1U) % COMMANDE_FILE_TAILLE;
		__set_PRIMASK(primask);

		if (trame.longueur >= 2 && trame.octets[0] == 'p' && trame.octets[1] == ',') {
			traiter_profil(&trame);
			continue;
		}
		// d : ancienne consigne entière, a : angle véhicule en dixièmes.
		if (trame.longueur < COMMANDE_LONGUEUR || trame.octets[0] != 'v')
			continue;
		char mode = trame.octets[6];
		if (mode != 'd' && mode != 'a')
			continue;
		if (trame.longueur != COMMANDE_LONGUEUR + (mode == 'a'))
			continue;
		int32_t vitesse = lire_chiffres(&trame.octets[1], 5);
		int32_t direction = lire_chiffres(&trame.octets[7], trame.longueur - 7);
		if (vitesse < 0 || direction < 0 ||
		    HAL_GetTick() - trame.reception_ms >= profil.watchdog_ms)
			continue;

		vitesse -= COMMANDE_VITESSE_OFFSET;
		if (mode == 'a' && direction > 1800)
			continue;
		__disable_irq();
		vitesse_consigne_mm_s = vitesse;
		direction_consigne_ddeg = mode == 'a' ? direction - 900 : (direction - 90) * 10;
		commande_reception_ms = trame.reception_ms;
		commande_active = 1;
#ifdef DEBUG
		commande_a_mesurer = 1;
#endif
		__set_PRIMASK(primask);
	}
}


void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef* htim)
{
	if (htim != &htim2 || htim->Channel != HAL_TIM_ACTIVE_CHANNEL_1)
		return;

	static uint32_t descendant_us;
	static uint8_t descendant_en_attente;
	uint32_t capture_us = __HAL_TIM_GET_COMPARE(htim, TIM_CHANNEL_1);
	uint8_t niveau_haut = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_0) == GPIO_PIN_SET;

	// Une capture manquée peut associer le mauvais début à la fin de l’impulsion.
	if (__HAL_TIM_GET_FLAG(htim, TIM_FLAG_CC1OF)) {
		__HAL_TIM_CLEAR_FLAG(htim, TIM_FLAG_CC1OF);
		descendant_en_attente = 0;
		return;
	}
	if (!niveau_haut) {
		descendant_us = capture_us;
		descendant_en_attente = 1;
		return;
	}
	if (!descendant_en_attente)
		return;
	descendant_en_attente = 0;
	// Un parasite bref ne met à jour ni la vitesse ni les compteurs d’arrêt.
	if (capture_us - descendant_us < (uint32_t)profil.fourche_filtre_us)
		return;

	// Garder l’horodatage descendant pour mesurer les intervalles comme auparavant.
	uint32_t intervalle = descendant_us - dernier_front_fourche_us;
	if (fronts_fourche != 0 && intervalle < 300U)
		return;

	static uint32_t tableau_intervalles_us[16];
	static uint32_t indice;
	front_fourche = 1;
	intervalle_fourche_us = fronts_fourche != 0 && intervalle < SENS_REPOS_FOURCHE_US ? intervalle : 0;
	dernier_front_fourche_us = descendant_us;
	if (fronts_fourche++ == 0 || intervalle > 100000U) {
		memset(tableau_intervalles_us, 0, sizeof tableau_intervalles_us);
		indice = 0;
		return;
	}

	// Moyenner les derniers intervalles jusqu’à couvrir 10 ms ou 16 mesures.
	tableau_intervalles_us[indice] = intervalle;
	uint32_t somme = 0;
	uint32_t nombre = 0;
	uint32_t i = indice;
	do {
		if (tableau_intervalles_us[i] == 0)
			break;
		somme += tableau_intervalles_us[i];
		i = (i + 15U) % 16U;
		++nombre;
	} while (somme < 10000U && nombre < 16U);
	indice = (indice + 1U) % 16U;
	vitesse_mesuree_m_s = (DISTANCE_FRONT_MM_US / 1000.0f) * nombre / somme;
	vitesse_mesuree_mm_s = 1000 * vitesse_mesuree_m_s;
}

static void piloter_esc(float consigne, float mesure, uint8_t arret,
                        uint8_t repos_fourche, uint32_t maintenant)
{
	if (reinitialiser_pi) {
		esc.integrale = esc.erreur_precedente = 0;
		reinitialiser_pi = 0;
	}
	esc_cycle(&esc, &profil, VAR_0, maintenant, consigne, mesure, arret);
	__HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, esc.pwm_us);
	indicateurs_esc = esc.frein_memorise | (arret << 1) | (repos_fourche << 2) |
	                  (commande_active << 3);
	transition_sens_esc = esc.etat == ESC_INITIALISATION || esc.etat == ESC_DESARMEMENT ||
	                      esc.etat == ESC_ARMEMENT_ARRIERE;
	if (repos_fourche)
		sens_repli_esc = 0;
	// Un frein ou la roue libre ne retournent jamais le signe de repli.
	if ((esc.etat == ESC_AVANT && esc.q > 0) || (esc.etat == ESC_ARRIERE && esc.q < 0)) {
		int8_t sens = esc.etat == ESC_AVANT ? 1 : -1;
		if (sens_traction != 0 && sens != sens_traction) {
			premier_front_reprise_esc = fronts_fourche;
			reprise_fourche_esc = 1;
		}
		sens_traction = sens_repli_esc = sens;
	}
}

// Position servo en dixièmes. Le centre mécanique correspond à -offset
// dans le repère du véhicule. Les deux extrémités restent fixes.
static int32_t position_direction(const Profil *p, int32_t angle, int32_t offset)
{
	if (angle >= p->angle_max_gauche_ddeg)
		return p->gauche * 10;
	if (angle <= p->angle_max_droite_ddeg)
		return p->droite * 10;
	int32_t corrige = angle + offset;
	int32_t limite = corrige >= 0 ? p->angle_max_gauche_ddeg : p->angle_max_droite_ddeg;
	int32_t butee = corrige >= 0 ? p->gauche : p->droite;
	int32_t plage = abs(limite + offset);
	int32_t course = abs(butee - p->centre) * 10;
	int32_t pas = (abs(corrige) * course + plage / 2) / plage;
	return p->centre * 10 + (corrige >= 0 ? pas : -pas);
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef* htim)
{
	if (htim->Instance != TIM6)
		return;

	static uint8_t cycles_sans_front;
	HAL_GPIO_WritePin(LED2_GPIO_Port, LED2_Pin,1);

	// TIM2 peut préempter TIM6. Consommer le front et remettre la vitesse à zéro ensemble.
	uint32_t primask = __get_PRIMASK();
	__disable_irq();
	if (front_fourche) {
		front_fourche = 0;
		cycles_sans_front = 0;
	} else if (cycles_sans_front < 3) {
		++cycles_sans_front;
	}
	if (cycles_sans_front >= 2) {
		vitesse_mesuree_m_s = 0.0f;
		vitesse_mesuree_mm_s = 0;
	}
	if (reprise_fourche_esc && fronts_fourche - premier_front_reprise_esc >= 2U)
		reprise_fourche_esc = 0;
	float mesure = reprise_fourche_esc ? 0.0f : vitesse_mesuree_m_s;
	uint8_t repos_fourche = fronts_fourche == 0 ||
	                        __HAL_TIM_GET_COUNTER(&htim2) - dernier_front_fourche_us >= SENS_REPOS_FOURCHE_US;
	__set_PRIMASK(primask);

	// Le troisième cycle sans front confirme le zéro du deuxième pendant 20 ms.
	uint32_t maintenant = HAL_GetTick();
	if (commande_active && maintenant - commande_reception_ms >= profil.watchdog_ms)
		commande_active = 0;
	int32_t direction_deg = commande_active ? direction_consigne_ddeg / 10 : 0;
	vitesse_consigne_m_s = commande_active ? vitesse_consigne_mm_s / 1000.0f : 0.0f;
	piloter_esc(vitesse_consigne_m_s, mesure, cycles_sans_front >= 3, repos_fourche, maintenant);

	if (!direction_prete) {
		HAL_GPIO_WritePin(LED2_GPIO_Port, LED2_Pin, 0);
		return;
	}

	////////////////////Direction////////////////////
	if (DIR_TYPE == 'A') {
			if (direction_deg < -18) direction_deg = -18;
			if (direction_deg > 18) direction_deg = 18;
			AX12_SetGoal(direction_deg);
	}
	if (DIR_TYPE == 'H') {
		int32_t position = profil.centre * 10;
		if (commande_active) {
			int32_t offset = vitesse_consigne_mm_s < 0 ? profil.offset_arriere_ddeg : profil.offset_avant_ddeg;
			position = position_direction(&profil, direction_consigne_ddeg, offset);
		}
		int entier = -position / 10;
		int voisin = entier + (position > 0 ? -1 : 1);
		controlPositionIJOGHerkuleXInterpole(MOT1, entier, voisin, abs(position % 10), 0);
	}
	if (DIR_TYPE == 'P') {
		int32_t dc;
		if (direction_deg >= 0)		  // GAUCHE
		{
			dc = DIR_MILIEU	+ (float) direction_deg * 10 / profil.angle_max_gauche_ddeg * (DIR_GAUCHE - DIR_MILIEU);
		}
		if (direction_deg < 0)		  // DROITE
		{
			dc = DIR_MILIEU	- (float) direction_deg * 10 / -profil.angle_max_droite_ddeg * (DIR_DROITE - DIR_MILIEU);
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
#ifdef DEBUG
	if (commande_a_mesurer) {
		commande_a_mesurer = 0;
		if (commande_active) {
			uint32_t delai = HAL_GetTick() - commande_reception_ms;
			if (delai_commandes_ms[0] == 0 || delai < delai_commandes_ms[1])
				delai_commandes_ms[1] = delai;
			if (delai > delai_commandes_ms[2])
				delai_commandes_ms[2] = delai;
			++delai_commandes_ms[0];
		}
	}
#endif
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
