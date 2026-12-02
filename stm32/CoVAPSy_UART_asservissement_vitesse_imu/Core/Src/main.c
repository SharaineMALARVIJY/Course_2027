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
#include <math.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define DISTANCE_1_TOUR_AXE_TRANSMISSION_MM 79
#define PROFIL_VALIDITE_MS 700U
#define PROFIL_NOM_MAX 16
#define UART_TRAME_MAX 80
#define COMMANDE_VITESSE_OFFSET 4000
#define COMMANDE_LONGUEUR 10
#define COMMANDE_FILE_TAILLE 8
#define AFFICHAGE 1
#define TELEMETRIE_PERIODE_MS 25U // 40 Hz, independamment de la publication ROS.
#define ESC_CONTROLE_S 0.020f
#define ESC_FREIN_COMMANDE 0.30f
#define ESC_FREIN_MIN_MS 40U
#define ESC_FREIN_MAX_MS 200U
#define ESC_NEUTRE_ARMEMENT_MS 200U
#define ESC_MAX_AVANT 1.0f
#define ESC_ANTICIPATION_AVANT_MAX 0.04f
#define ESC_ANTICIPATION_AVANT_PAR_M_S 0.16f
#define ESC_ANTICIPATION_ARRIERE_MAX 0.04f
#define ESC_ANTICIPATION_ARRIERE_PAR_M_S 0.16f
#define ESC_MAX_ARRIERE 0.30f
#define ESC_GAIN_INTEGRAL_ARRIERE 2.0f
#define SENS_FOND_IMU_MS 250U
#define SENS_FENETRE_DEPART_MS 200U
#define SENS_ECHANTILLON_MAX_MS 60U
#define SENS_BRUIT_ACCEL_M_S2 0.10f
#define SENS_BIAIS_ACCEL_M_S2 0.20f
#define SENS_IMPULSION_MIN_M_S 0.018f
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
typedef struct {
	char nom[PROFIL_NOM_MAX + 1];
	float kp;
	float ti;
	int32_t centre;
	int32_t offset;
	int32_t gauche;
	int32_t droite;
	uint32_t watchdog_ms;
	uint8_t sonar_actif;
} Profil;

// Profil de démarrage utilisé jusqu’à la première configuration acceptée.
static Profil profil = {
	.nom = "--CoVAPSy 2026--",
	.kp = 0.050f,
	.ti = 0.4f,
	.centre = 0,
	.offset = -3,
	.gauche = DIR_GAUCHE - DIR_MILIEU,
	.droite = DIR_DROITE - DIR_MILIEU,
	.watchdog_ms = 2000U,
	.sonar_actif = 0,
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
float vitesse_consigne_m_s = 0;
static volatile int32_t vitesse_consigne_mm_s;
volatile int32_t vitesse_mesuree_mm_s = 0;
static volatile int32_t direction_consigne_deg;
float echelon_consigne_m_s = 2;
float echelon_commande = 0.0;
float commande;
static volatile uint8_t front_fourche;
static volatile uint8_t fourche_en_mouvement;
static volatile uint32_t arrets_fourche;
uint32_t i;
uint8_t temp;
static u8g_t u8g;
uint32_t tensionBatterie;
// Mémoriser le dernier sens de traction pour la séquence d’armement de l’ESC.
static int8_t sens_traction;
// Repli télémétrique limité au mouvement en cours, effacé à l’arrêt confirmé.
static volatile int8_t sens_repli_esc;
static volatile uint8_t transition_sens_esc;
static volatile float integrale_pi;
static volatile float borne_integrale_pi = ESC_MAX_AVANT;
#ifdef DEBUG
// Lisibles par ST-LINK, sans changer le protocole UART.
static uint8_t commande_a_mesurer;
static volatile uint32_t delai_commandes_ms[3]; // nombre, minimum, maximum
#endif
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
void cmd_vitesse_0_1(float commande_0_1);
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
static uint16_t sonar_distance_mm;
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
		sonar_distance_mm = 0;
		if (__HAL_I2C_GET_FLAG(&hi2c1, I2C_FLAG_BUSY) ||
		    HAL_I2C_Mem_Read(&hi2c1, SONAR_ADRESSE, SONAR_REG_DISTANCE, I2C_MEMADD_SIZE_8BIT,
		                     donnees, sizeof donnees, SONAR_I2C_TIMEOUT_MS) != HAL_OK) {
			sonar_etat = SONAR_PANNE_I2C;
			return;
		}

		uint16_t distance_cm = ((uint16_t)donnees[0] << 8) | donnees[1];
		if (distance_cm == 0 || distance_cm >= SONAR_SANS_ECHO_CM) {
			sonar_etat = SONAR_HORS_PORTEE;
			return;
		}
		sonar_distance_mm = distance_cm * 10U;
		sonar_etat = SONAR_VALIDE;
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
		sonar_distance_mm = 0;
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

// Reprendre la configuration au prochain créneau si le capteur répond tard au démarrage.
static uint8_t configurer_imu(void)
{
	static size_t indice;
	static uint8_t configuration[][2] = {
		{PAGE_SWAP, 0}, {MODE_REG, 0}, {PAGE_SWAP, 1},
		{ACC_CONF, 0x08}, {GYR_CONF_0, 0x23}, {GYR_CONF_1, 0}, {MAG_CONF, 0x1B},
		{PAGE_SWAP, 0}, {TEMP_SOURCE, 0x01}, {UNIT_SEL, 0x00}, {PWR_MODE, 0x00},
		{MODE_REG, FUSION_MODE},
	};

	// Une transaction par appel, avec un intervalle entre les changements de mode.
	if (indice < sizeof configuration / sizeof configuration[0]) {
		if (__HAL_I2C_GET_FLAG(&hi2c1, I2C_FLAG_BUSY))
			return 0;
		if (HAL_I2C_Master_Transmit(&hi2c1, ADRESSE_BNO << 1, configuration[indice],
		                            sizeof configuration[indice], IMU_I2C_TIMEOUT_MS) == HAL_OK)
			++indice;
		else
			indice = 0;
		return 0;
	}

	uint8_t mode;
	if (lire_registres_imu(MODE_REG, &mode, 1) && (mode & 0x0F) == FUSION_MODE)
		return 1;
	indice = 0;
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
	uint32_t arrets_observes, debut_phase, dernier_echantillon;
	float biais, impulsion;
	int8_t sens;
	uint8_t roulait, imu_precedente_valide;
} EstimationSens;

static int8_t actualiser_sens(EstimationSens *estimation, uint32_t maintenant,
                              uint32_t arrets, uint8_t roule, int32_t magnitude,
                              uint8_t transition_esc, uint8_t imu_valide, int32_t accel_x_brut)
{
	uint32_t intervalle = maintenant - estimation->dernier_echantillon;
	estimation->dernier_echantillon = maintenant;
	// Le compteur permet de voir un arrêt même si la fourche repart entre deux lectures IMU.
	if (arrets != estimation->arrets_observes) {
		estimation->arrets_observes = arrets;
		estimation->sens = 0;
		estimation->impulsion = 0.0f;
		estimation->imu_precedente_valide = 0;
		estimation->roulait = 0;
		estimation->debut_phase = maintenant;
	}
	if (roule != estimation->roulait) {
		estimation->roulait = roule;
		estimation->debut_phase = maintenant;
	}
	// Un sens acquis reste valable jusqu'à l'arrêt, même pendant le freinage.
	if (estimation->sens != 0)
		return estimation->sens;
	if (transition_esc) {
		// Un à-coup de freinage après un zéro de la fourche ne constitue pas un départ.
		estimation->impulsion = 0.0f;
		estimation->imu_precedente_valide = 0;
		estimation->debut_phase = maintenant;
		return 0;
	}
	uint32_t duree_phase = maintenant - estimation->debut_phase;
	// Passé le départ, une accélération peut provenir du freinage ou d’un changement d’allure.
	if (roule && duree_phase >= SENS_FENETRE_DEPART_MS)
		return 0;

	uint8_t intervalle_valide = imu_valide && estimation->imu_precedente_valide &&
	                            intervalle <= SENS_ECHANTILLON_MAX_MS;
	estimation->imu_precedente_valide = imu_valide;
	if (!intervalle_valide) {
		estimation->impulsion = 0.0f;
		return 0;
	}

	float accel = (float)accel_x_brut * 0.01f - estimation->biais;
	if (!roule) {
		// Oublier progressivement une secousse qui ne fait pas tourner la fourche.
		estimation->impulsion *= 1.0f - 0.006f * intervalle;
		if (duree_phase >= SENS_FOND_IMU_MS && fabsf(accel) <= SENS_BIAIS_ACCEL_M_S2)
			estimation->biais += accel * 0.0625f;
	}
	if (fabsf(accel) >= SENS_BRUIT_ACCEL_M_S2)
		estimation->impulsion += accel * (0.001f * intervalle);
	if (roule && magnitude > 0 && fabsf(estimation->impulsion) >= SENS_IMPULSION_MIN_M_S)
		estimation->sens = estimation->impulsion < 0.0f ? -1 : 1;
	return estimation->sens;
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
	snprintf(texte, taille, "%s%s%u.%03u %s", label, valeur < 0 ? "-" : "",
	         (unsigned int)(absolu / 1000), (unsigned int)(absolu % 1000), unite);
}

typedef enum {
	ECRAN_PRINCIPAL,
	ECRAN_SONAR,
	ECRAN_ASSERVISSEMENT,
	ECRAN_DIRECTION,
	ECRAN_NOMBRE_VUES
} VueEcran;

static uint8_t preparer_vue_ecran(VueEcran vue, char lignes[5][32],
                                  int32_t vitesse, uint8_t vitesse_valide,
                                  const MesureImu *imu, uint8_t imu_valide)
{
	// Le texte et les marques restent fixes pendant les transferts de la vue.
	memset(lignes, 0, 5 * sizeof lignes[0]);
	switch (vue) {
	case ECRAN_PRINCIPAL:
		snprintf(lignes[0], sizeof lignes[0], "%s", profil.nom);
		formater_milli(lignes[1], sizeof lignes[1], "Vit : ", vitesse, "m/s");
		snprintf(lignes[2], sizeof lignes[2], "Vbat : %5u mV", (unsigned int)tensionBatterie);
		formater_milli(lignes[3], sizeof lignes[3], "Yaw : ", yaw_ecran_mdeg(imu), "deg");
		formater_milli(lignes[4], sizeof lignes[4], "Gz : ",
		               lroundf(imu->gyro_brut * IMU_GYRO_MRAD_S_PAR_POINT), "rad/s");
		return (vitesse_valide ? 0 : 1U << 1) | (imu_valide ? 0 : (1U << 3) | (1U << 4));
	case ECRAN_SONAR:
		snprintf(lignes[0], sizeof lignes[0], "Sonar SRF10");
		if (!profil.sonar_actif) {
			snprintf(lignes[1], sizeof lignes[1], "Dist : disabled");
			return 0;
		}
		switch (sonar_etat) {
		case SONAR_VALIDE:
			formater_milli(lignes[1], sizeof lignes[1], "Dist : ", sonar_distance_mm, "m");
			return 0;
		case SONAR_HORS_PORTEE:
			snprintf(lignes[1], sizeof lignes[1], "Dist : no_echo");
			break;
		case SONAR_PANNE_I2C:
			snprintf(lignes[1], sizeof lignes[1], "Dist : I2C error");
			break;
		case SONAR_INCONNU:
			snprintf(lignes[1], sizeof lignes[1], "Dist : --");
			break;
		}
		return 1U << 1;
	case ECRAN_ASSERVISSEMENT:
		snprintf(lignes[0], sizeof lignes[0], "Asservissement");
		formater_milli(lignes[1], sizeof lignes[1], "Kp : ", lroundf(profil.kp * 1000.0f), "");
		formater_milli(lignes[2], sizeof lignes[2], "Ti : ", lroundf(profil.ti * 1000.0f), "s");
		snprintf(lignes[3], sizeof lignes[3], "WD : %lu ms", (unsigned long)profil.watchdog_ms);
		// Formater le PI uniquement sur cette page, hors de TIM6.
		int32_t integrale_milli = lroundf(integrale_pi * 1000.0f);
		formater_milli(lignes[4], sizeof lignes[4], "I : ", integrale_milli, "");
		size_t longueur = strlen(lignes[4]);
		formater_milli(lignes[4] + longueur, sizeof lignes[4] - longueur, "/ ",
		               lroundf(borne_integrale_pi * 1000.0f), "");
		break;
	case ECRAN_DIRECTION:
		snprintf(lignes[0], sizeof lignes[0], "Direction");
		snprintf(lignes[1], sizeof lignes[1], "Centre : %ld deg", (long)profil.centre);
		snprintf(lignes[2], sizeof lignes[2], "Offset : %ld deg", (long)profil.offset);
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
	HAL_TIM_IC_Start_IT(&htim2, TIM_CHANNEL_1);
	cmd_vitesse_0_1(0);
	HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
	__HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_4, DIR_MILIEU);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4);

	vitesse_consigne_m_s = 0.0;
	direction_consigne_deg = 0;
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
  HAL_TIM_Base_Start_IT(&htim6);
  uint32_t debut = HAL_GetTick();
  uint32_t derniere_config_imu = debut - IMU_CONFIG_PERIODE_MS;
  uint32_t derniere_batterie = debut - BATTERIE_PERIODE_MS;
  uint32_t derniere_telemetrie = debut - TELEMETRIE_PERIODE_MS;
  uint32_t dernier_affichage = debut - ECRAN_PERIODE_MS;
  MesureImu imu = {.qw = IMU_QUATERNION_ECHELLE};
  uint8_t imu_valide = 0;
  int32_t vitesse_publiee = 0;
  uint8_t vitesse_valide = 1;
  EstimationSens estimation = {.debut_phase = debut, .dernier_echantillon = debut};
  char lignes_ecran[5][32];
  uint8_t page_ecran = 0;
  uint8_t lignes_invalides = 0;
  uint8_t vue_a_rafraichir = 1;
  VueEcran vue_ecran = ECRAN_PRINCIPAL;
  GPIO_PinState haut_precedent = HAL_GPIO_ReadPin(BP1_GPIO_Port, BP1_Pin);
  GPIO_PinState bas_precedent = HAL_GPIO_ReadPin(BP2_GPIO_Port, BP2_Pin);
  uint8_t imu_pret = 0;

  while (1)
  {
		traiter_commandes_uart();
		uint32_t maintenant = HAL_GetTick();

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
			// Capturer ensemble la magnitude et les événements de la fourche.
			uint32_t primask = __get_PRIMASK();
			__disable_irq();
			int32_t magnitude = vitesse_mesuree_mm_s;
			uint8_t roule = fourche_en_mouvement;
			uint32_t arrets = arrets_fourche;
			int8_t sens_esc = sens_repli_esc;
			uint8_t transition_esc = transition_sens_esc;
			__set_PRIMASK(primask);
			int8_t sens = actualiser_sens(&estimation, HAL_GetTick(), arrets, roule, magnitude,
			                              transition_esc, imu_valide, imu.accel_x_brut);
			vitesse_valide = !roule || sens != 0;
			// Le x reste visible lorsque le signe provient du repli ESC.
			int8_t sens_publie = sens != 0 ? sens : sens_esc;
			vitesse_publiee = sens_publie < 0 ? -magnitude : magnitude;
			// L’IRQ possède ce tampon jusqu’à la fin du TX. Une nouvelle trame
			// ne peut l’écraser qu’après la fin ou l’abandon du transfert précédent.
			static char trame[128];
			if (huart2.gState != HAL_UART_STATE_READY)
				HAL_UART_AbortTransmit(&huart2); // La trame précédente avait un créneau entier.
			int longueur = snprintf(trame, sizeof trame,
			                        "t,%ld,%lu,%ld,%ld,%ld,%ld,%d,%ld,%ld,%u,%u,%u\r\n",
			                        (long)vitesse_publiee, (unsigned long)tensionBatterie,
			                        (long)imu.qx, (long)imu.qy, (long)imu.qz, (long)imu.qw,
			                        (int)imu.gyro_brut,
			                        (long)imu.accel_x_brut, (long)imu.accel_y_brut,
			                        (unsigned int)imu_valide, (unsigned int)sonar_distance_mm,
			                        (unsigned int)(sonar_etat == SONAR_VALIDE));
			HAL_UART_Transmit_IT(&huart2, (uint8_t *)trame, longueur);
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
			}

			// Une bande après chaque trame pour laisser le prochain créneau à la télémétrie.
			if (envoyer_telemetrie) {
				if (!page_ecran && (vue_a_rafraichir ||
				    maintenant - dernier_affichage >= ECRAN_PERIODE_MS)) {
					lignes_invalides = preparer_vue_ecran(vue_ecran, lignes_ecran,
					                                      vitesse_publiee, vitesse_valide, &imu, imu_valide);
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

// Les anciens profils omettent le dernier champ et désactivent le sonar.
static uint8_t lire_options_profil(char *nom, uint8_t *sonar_actif)
{
	char *separateur = strchr(nom, ',');
	*sonar_actif = 0;
	if (separateur != NULL) {
		const char *valeur = separateur + 1;
		if (strcmp(valeur, "0") != 0 && strcmp(valeur, "1") != 0)
			return 0;
		*sonar_actif = valeur[0] == '1';
		*separateur = '\0';
	}
	return nom_profil_valide(nom);
}

// Vérifier le format puis appliquer le profil entier avant d’envoyer sa confirmation.
static void traiter_profil(TrameCommande *trame)
{
	char *champ = (char *)trame->octets + 2;
	int32_t id, kp, ti, centre, offset, gauche, droite, watchdog;
	uint8_t sonar_actif;
	const char *resultat = "invalide";

	if (!lire_champ_profil(&champ, &id) || id < 1 || id > 99999999)
		return;

	if (HAL_GetTick() - trame->reception_ms >= PROFIL_VALIDITE_MS) {
		resultat = "expire";
	} else if (memchr(trame->octets, 0, trame->longueur) == NULL &&
	    lire_champ_profil(&champ, &kp) && lire_champ_profil(&champ, &ti) &&
	    lire_champ_profil(&champ, &centre) && lire_champ_profil(&champ, &offset) &&
	    lire_champ_profil(&champ, &gauche) && lire_champ_profil(&champ, &droite) &&
	    lire_champ_profil(&champ, &watchdog) && lire_options_profil(champ, &sonar_actif) &&
	    ti > 0 && watchdog >= 0) {
		Profil candidat = {
			.kp = kp / 1000000.0f,
			.ti = ti / 1000000.0f,
			.centre = centre,
			.offset = offset,
			.gauche = gauche,
			.droite = droite,
			.watchdog_ms = watchdog,
			.sonar_actif = sonar_actif,
		};
		strcpy(candidat.nom, champ);

		uint32_t primask = __get_PRIMASK();
		__disable_irq();
		if (vitesse_mesuree_mm_s == 0 &&
		    __HAL_TIM_GET_COMPARE(&htim1, TIM_CHANNEL_1) == VAR_0 &&
		    (!commande_active || vitesse_consigne_mm_s == 0)) {
			profil = candidat;
			if (!profil.sonar_actif) {
				sonar_conversion_en_cours = 0;
				sonar_distance_mm = 0;
				sonar_etat = SONAR_INCONNU;
			}
			reinitialiser_pi = 1;
			resultat = "ok";
		} else {
			resultat = "mouvement";
		}
		__set_PRIMASK(primask);
	}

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
#ifdef DEBUG
		commande_a_mesurer = 1;
#endif
		__set_PRIMASK(primask);
	}
}


void cmd_vitesse_0_1(float commande_0_1)
{
	uint32_t dc = VAR_0;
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
		front_fourche = 1;
		fourche_en_mouvement = 1;
		if (mesure_us - mesure_precedente_us > 100000U) //cas d'un nouveau départ
		{
			for(indice=0;indice<16;indice++)
			{
				tableau_intervalles_us[indice] = 0;
			}
			indice=0;
		}
		else //cas où on tourne depuis plus d'un intervalle
		{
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

typedef enum {
	ESC_NEUTRE,
	ESC_AVANT,
	ESC_FREIN_AVANT,
	ESC_ARMEMENT_ARRIERE,
	ESC_ARRIERE,
	ESC_ATTENTE_AVANT,
	ESC_ATTENTE_ARRIERE
} EtatEsc;

static void piloter_esc(float consigne, float mesure, uint8_t arret_confirme, uint32_t maintenant)
{
	static EtatEsc etat = ESC_NEUTRE;
	static uint32_t debut_etat;
	static float erreur_precedente;
	EtatEsc suivant = etat;
	float sortie = 0.0f;

	if (consigne == 0.0f) {
		suivant = ESC_NEUTRE;
	} else {
		switch (etat) {
		case ESC_NEUTRE:
			if (consigne > 0.0f)
				suivant = arret_confirme ? ESC_AVANT : ESC_ATTENTE_AVANT;
			else if (sens_traction < 0)
				suivant = ESC_ARRIERE;
			else
				suivant = ESC_FREIN_AVANT;
			break;
		case ESC_AVANT:
			if (consigne < 0.0f)
				suivant = ESC_FREIN_AVANT;
			break;
		// Premier signal négatif de la séquence de freinage puis recul.
		case ESC_FREIN_AVANT:
			if (consigne > 0.0f)
				suivant = ESC_ATTENTE_AVANT;
			else if (arret_confirme && maintenant - debut_etat >= ESC_FREIN_MIN_MS)
				suivant = ESC_ARMEMENT_ARRIERE;
			else if (maintenant - debut_etat >= ESC_FREIN_MAX_MS)
				suivant = ESC_ATTENTE_ARRIERE;
			break;
		// Le deuxième signal négatif exige un arrêt confirmé et 200 ms au neutre.
		case ESC_ARMEMENT_ARRIERE:
			if (consigne > 0.0f)
				suivant = ESC_ATTENTE_AVANT;
			else if (!arret_confirme)
				suivant = ESC_ATTENTE_ARRIERE;
			else if (maintenant - debut_etat >= ESC_NEUTRE_ARMEMENT_MS)
				suivant = ESC_ARRIERE;
			break;
		case ESC_ARRIERE:
			if (consigne > 0.0f)
				suivant = ESC_ATTENTE_AVANT;
			break;
		case ESC_ATTENTE_AVANT:
			if (consigne < 0.0f)
				suivant = sens_traction < 0 ? ESC_ARRIERE : ESC_FREIN_AVANT;
			else if (arret_confirme)
				suivant = ESC_AVANT;
			break;
		case ESC_ATTENTE_ARRIERE:
			// Après le freinage, rester au neutre tant que la fourche détecte du mouvement.
			if (consigne > 0.0f)
				suivant = ESC_ATTENTE_AVANT;
			else if (arret_confirme)
				suivant = ESC_ARMEMENT_ARRIERE;
			break;
		}
	}

	// Le freinage et le neutre ne reprennent aucune mémoire du PI précédent.
	if (suivant != etat || reinitialiser_pi) {
		integrale_pi = 0.0f;
		erreur_precedente = 0.0f;
		reinitialiser_pi = 0;
	}
	if (suivant != etat) {
		etat = suivant;
		debut_etat = maintenant;
	}

	transition_sens_esc = etat == ESC_FREIN_AVANT || etat == ESC_ARMEMENT_ARRIERE ||
	                      etat == ESC_ATTENTE_AVANT || etat == ESC_ATTENTE_ARRIERE;
	// Garder le sens précédent à travers un zéro transitoire pendant l’inversion.
	if (arret_confirme && !transition_sens_esc)
		sens_repli_esc = 0;
	if (etat == ESC_FREIN_AVANT) {
		// Ce PWM négatif freine la marche avant. Le dernier sens de traction reste valable.
		sortie = -ESC_FREIN_COMMANDE;
	} else if (etat == ESC_AVANT || etat == ESC_ARRIERE) {
		float borne = etat == ESC_ARRIERE ? ESC_MAX_ARRIERE : ESC_MAX_AVANT;
		borne_integrale_pi = borne;
		float cible = fabsf(consigne);
		float erreur = cible - mesure;
		// Compenser une partie du seuil de traction, uniquement dans le sens engagé.
		float anticipation = etat == ESC_AVANT ?
			fminf(ESC_ANTICIPATION_AVANT_MAX, ESC_ANTICIPATION_AVANT_PAR_M_S * cible) :
			fminf(ESC_ANTICIPATION_ARRIERE_MAX, ESC_ANTICIPATION_ARRIERE_PAR_M_S * cible);
		float commande_sans_integrale = profil.kp * erreur + anticipation;
		float increment = profil.kp * ESC_CONTROLE_S / (2.0f * profil.ti)
		                  * (erreur + erreur_precedente);
		// Corriger plus vite l’écart de suivi en marche arrière.
		if (etat == ESC_ARRIERE)
			increment *= ESC_GAIN_INTEGRAL_ARRIERE;
		float integrale = integrale_pi;
		float demande = commande_sans_integrale + integrale;
		// Bloquer l’accumulation vers une saturation et autoriser la désaturation.
		if (!((demande >= borne && increment > 0.0f) ||
		      (demande <= 0.0f && increment < 0.0f))) {
			integrale = fmaxf(-borne, fminf(borne, integrale + increment));
			integrale_pi = integrale;
		}
		erreur_precedente = erreur;
		sortie = fmaxf(0.0f, fminf(borne, commande_sans_integrale + integrale));
		if (sortie > 0.0f) {
			sens_traction = etat == ESC_ARRIERE ? -1 : 1;
			sens_repli_esc = sens_traction;
		}
		if (etat == ESC_ARRIERE)
			sortie = -sortie;
	}

	commande = sortie;
	cmd_vitesse_0_1(sortie);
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
	if (cycles_sans_front >= 3 && fourche_en_mouvement) {
		fourche_en_mouvement = 0;
		++arrets_fourche;
	}
	float mesure = vitesse_mesuree_m_s;
	__set_PRIMASK(primask);

	// Le troisième cycle sans front confirme le zéro du deuxième pendant 20 ms.
	uint32_t maintenant = HAL_GetTick();
	if (commande_active && maintenant - commande_reception_ms >= profil.watchdog_ms)
		commande_active = 0;
	int32_t direction_deg = commande_active ? direction_consigne_deg : 0;
	vitesse_consigne_m_s = commande_active ? vitesse_consigne_mm_s / 1000.0f : 0.0f;
	piloter_esc(vitesse_consigne_m_s, mesure, cycles_sans_front >= 3, maintenant);

	////////////////////Direction////////////////////
	if (DIR_TYPE == 'A') {
			if (direction_deg < -18) direction_deg = -18;
			if (direction_deg > 18) direction_deg = 18;
			AX12_SetGoal(direction_deg);
	}
	if (DIR_TYPE == 'H') {
		// L’offset corrige les consignes actives. Au repos, le servo revient au centre.
		if (commande_active)
			direction_deg += profil.offset;
		if (direction_deg < -ANGLE_MAX) direction_deg = -ANGLE_MAX;
		if (direction_deg > ANGLE_MAX) direction_deg = ANGLE_MAX;

		int32_t amplitude = direction_deg <= 0 ?
			profil.centre - profil.droite : profil.gauche - profil.centre;
		int32_t direction_herkulex = profil.centre + (int64_t)direction_deg * amplitude / ANGLE_MAX;
		controlPositionIJOGHerkuleX(MOT1, -(int) direction_herkulex, 0);
	}
	if (DIR_TYPE == 'P') {
		int32_t dc;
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
