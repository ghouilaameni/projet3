# Ports GPIO
PORT_BUTTON = 27 # Port GPIO du Bouton
PORT_LED = 4 # Port GPIO de la LED

ACQUISITION_ROOT = 'data/'

##################################################
#               LIDAR CONSTANTS
##################################################

PORT_LIDAR = "/dev/ttyUSB0"      # Port USB connecté au LiDAR

# Constantes de configuration du LiDAR
LIDAR_MIN_RANGE = 150                  # Portée minimale du LiDAR en mm
LIDAR_MAX_RANGE = 12000                # Portée maximale du LiDAR en mm

##################################################
#               CAMERA CONSTANTS
##################################################

DISPLAY_SIZE = (640, 480) # Taille d'affichage par défaut de la fenêtre

# Constantes de calibration
DIM_GRID = (7,6) # Dimension de la grille d'échecs (nombre de coins intérieurs par ligne et par colonne)
SQUARE_SIZE = 20 # Taille du carré en mm

##################################################
#               GPS CONSTANTS
##################################################

# Adresses I2C et USB des composants
GNSS_DEVICE_ADDR = 0x20           # Adresse I2C du module GNSS
LCD_DEVICE_ADDR = 0x27            # Adresse I2C de l'écran LCD

# Constantes des registres du GNSS
I2C_START_GET = 29
I2C_ID = 30
I2C_DATA_LEN_H = 31
I2C_DATA_LEN_L = 32
I2C_ALL_DATA = 33
I2C_GNSS_MODE = 34
I2C_SLEEP_MODE = 35

# Mode de sélection des satellites GNSS
GPS = 1
BEIDOU = 2
GPS_BEIDOU = 3
GLONASS = 4
GPS_GLONASS = 5
BEIDOU_GLONASS = 6
GPS_BEIDOU_GLONASS = 7

GNSS_MODES = {'gps':GPS,
              'beidou':BEIDOU,
              'glonass':GLONASS,
              'gps_beidou':GPS_BEIDOU,
              'gps_glonass':GPS_GLONASS,
              'beidou_glonass':BEIDOU_GLONASS,
              'gps_beidou_glonass':GPS_BEIDOU_GLONASS
            }

##################################################
#               IMU CONSTANTS
##################################################

# Adresses I2C et USB des composants
LSM6DSO_ADDR = 0x6B               # Adresse I2C du capteur LSM6DSO (Accéléromètre/Gyroscope)
LIS3MDL_ADDR = 0x1E              # Adresse I2C du capteur LIS3MDL (Magnétomètre)

# Constantes des registres de configuration de l'IMU
CTRL1_XL = 0x10                    # Registre de configuration de l'accéléromètre
CTRL2_G = 0x11                  # Registre de configuration du gyroscope
OUTX_L_A = 0x28                   # Registre de lecture de l'accéléromètre
OUTX_L_G = 0x22                  # Registre de lecture du gyroscope

# Mappages des fréquences (Hz) pour l'accéléromètre
CONFIG_XL_FREQ = {0: 0b0000,
				  12.5: 0b0001,
				  26: 0b0010,
				  52: 0b0011,
				  104: 0b0100,
				  208: 0b0101,
				  416: 0b0110,
				  833: 0b0111,
				  1660: 0b1000,
				  3330: 0b1001,
				  6660: 0b1010,
				  1.6: 0b1011}

# Mappages des plages (full-scale range) pour l'accéléromètre
CONFIG_XL_RANGE = {2: 0b00,
					16 : 0b01,
					4: 0b10,
					8: 0b11}

# Sensibilités des capteurs pour conversion des données brutes en unités physiques
CONFIG_XL_SENSITIVITY = {2: 0.061 / 1000.0,
						4: 0.122 / 1000.0,
						8: 0.244 / 1000.0,
						16: 0.488 / 1000.0}

# Mappages des fréquences (Hz) pour le gyroscope
CONFIG_G_FREQ = {0: 0b0000,
				  12.5: 0b0001,
				  26: 0b0010,
				  52: 0b0011,
				  104: 0b0100,
				  208: 0b0101,
				  416: 0b0110,
				  833: 0b0111,
				  1660: 0b1000,
				  3330: 0b1001,
				  6660: 0b1010}

# Mappages des plages (full-scale range) pour le gyroscope
CONFIG_G_RANGE = {250: 0b00,
					500: 0b01,
					1000: 0b10,
					2000: 0b11}

# Sensibilités des capteurs pour conversion des données brutes en unités physiques
CONFIG_G_SENSITIVITY = {125 : 4.375 / 1000.0,
						250 : 8.75 / 1000.0,
						500 : 17.50 / 1000.0,
						1000 : 35.0 / 1000.0,
						2000 : 70.0 / 1000.0}
