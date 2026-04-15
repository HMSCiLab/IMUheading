/*
This sketch combines magnetometer readings from an LIS3MDL and accelerometer
readings from an LSM6 to calculate a tilt-compensated magnetic heading and the 
downward acceleration in milligravity mG.
The following libraries are required:
Pololu's LSM6 and LIS3MDL 
Adafruit RTClib
The following hardware is used:
Pololu MinIMU-9 v6 IMU
Adafruit Feather M0 Basic Proto - ATSAMD21 Cortex M0
Adafruit FeatherWing - RTC + SD Add-on For All Feather Boards
*/

#include <Wire.h>
#include <LIS3MDL.h>
#include <LSM6.h>
#include <SPI.h>
#include <SD.h>
#include <RTClib.h>

LIS3MDL mag;
LSM6 imu;
RTC_PCF8523 rtc;
File SD_card;

/*
Calibration values; the default values of +/-32767 for each axis
lead to an assumed magnetometer bias of 0. Use the Calibrate example
program to determine appropriate values for your particular unit.
Make sure to comment and uncomment the appropriate values*/
/*The calibration values below are for the BassCam 2.0*/
//LIS3MDL::vector<int16_t> m_min = {-3626, 2329, -2774};
//LIS3MDL::vector<int16_t> m_max = {-3482, 2449, -2548};
/*The calibration values below are for the BassCam 1.0*/
LIS3MDL::vector<int16_t> m_min = {-2439, 2796, -2318};
LIS3MDL::vector<int16_t> m_max = {-2330, 2913, -2140};

float heading;
float total_heading = 0;
float acceleration;
float total_acceleration = 0;
char time[7];// formats time the into 6 digits
char date[9];// formats the date into 8 digits
const byte chip_select_pin = 10;

void setup()
{
  pinMode(chip_select_pin, OUTPUT);
  digitalWrite(chip_select_pin, HIGH);

  Serial.begin(57600);
  delay(1000);

  Wire.begin();
  
  if (! SD.begin(chip_select_pin))//Initialize the SD card 
    {
      Serial.println("Card failed, or not present");
    }
  else
    {
      Serial.println("SD card initialized");
    }

  SD_card = SD.open("motion.csv", FILE_WRITE);//Create or open motion.csv on SD card
  if (! SD_card) 
    {
      Serial.println("Couldn't open 'motion.csv'");
    }
  else 
    {
      Serial.println("SD card opened");
      SD_card.println("SD card opened"); // card is open
    }

  if (rtc.begin())//Initialize the RTC
    {
      Serial.println("RTC initialized");
      SD_card.println("RTC initialized"); 
    }
  else
    {
      Serial.println("Couldn't find RTC");
      Serial.flush();
      SD_card.println("Couldn't find RTC");
    }  

  if (!mag.init())
  {
    Serial.println("Failed to detect and initialize LIS3MDL magnetometer!");
    SD_card.println("Failed to detect and initialize LIS3MDL magnetometer!");
  }
  else
  {
    Serial.println("LIS3MDL magnetometer initalized");
    SD_card.println("LIS3MDL magnetometer initalized"); 
  }
  mag.enableDefault();

  if (!imu.init())
  {
    Serial.println("Failed to detect and initialize LSM6 IMU!");
    SD_card.println("Failed to detect and initialize LSM6 IMU!");
  }
  else
  {
    Serial.println("LSM6 IMU initialized");
    SD_card.println("LSM6 IMU initialized");    
  }
  imu.enableDefault();

  DateTime now = rtc.now();//reads the RTC and prints date and time to the SD card
  sprintf(date, "%02d/%02d/%04d", now.month(), now.day(), now.year());  
  sprintf(time, "%02d:%02d:%02d", now.hour(), now.minute(), now.second());
  Serial.print(date);
  Serial.print("\t");
  Serial.println(time);

  SD_card.print(date);
  SD_card.print("\t");
  SD_card.println(time);

  Serial.print("Time [hh:mm:ss]");
  Serial.print("\t");
  Serial.print("Acceleration [Gravity G,4]");
  Serial.print("\t");
  Serial.println("Heading [degrees]");

  SD_card.print("Time [hhmmss]");
  SD_card.print(",");
  SD_card.print("Acceleration [Gravity G,4]");
  SD_card.print(",");
  SD_card.println("Heading [degrees]");
}

void loop()
{
  for(byte i = 0; i < 50; i++) //take 50 samples and average
  {
    mag.read();
    imu.read();

    /*
    When given no arguments, the heading() function returns the angular
    difference in the horizontal plane between a default vector (the
    +X axis) and north, in degrees.
    */
    acceleration = imu.a.z;
    total_acceleration = total_acceleration + acceleration;
    heading = computeHeading();
    total_heading = total_heading + heading;

    /*
    To use a different vector as a reference, use the version of
    computeHeading() that takes a vector argument; for example, call it like this
    to use the -Z axis as a reference:
    */
    //float heading = computeHeading((LIS3MDL::vector<int>){0, 0, -1});
    delay(20);
  }
  total_heading = total_heading / 50;
  total_acceleration = ((total_acceleration / 50) * 0.061) / 1000;

  DateTime now = rtc.now();
  sprintf(time, "%02d:%02d:%02d", now.hour(), now.minute(), now.second()); 
  Serial.print(time);
  Serial.print("\t");
  Serial.print(total_acceleration,4);
  Serial.print("\t");
  Serial.println(total_heading);

  sprintf(time, "%02d%02d%02d", now.hour(), now.minute(), now.second());
  SD_card.print(time);
  SD_card.print(",");
  SD_card.print(total_acceleration,4);
  SD_card.print(",");
  SD_card.println(total_heading);

  SD_card.flush();

  total_heading = 0;
  total_acceleration = 0;
  
}

/*
Returns the angular difference in the horizontal plane between the
"from" vector and north, in degrees.

Description of heading algorithm:
Shift and scale the magnetic reading based on calibration data to find
the North vector. Use the acceleration readings to determine the Up
vector (gravity is measured as an upward acceleration). The cross
product of North and Up vectors is East. The vectors East and North
form a basis for the horizontal plane. The From vector is projected
into the horizontal plane and the angle between the projected vector
and horizontal north is returned.
*/
template <typename T> float computeHeading(LIS3MDL::vector<T> from)
{
  LIS3MDL::vector<int32_t> temp_m = {mag.m.x, mag.m.y, mag.m.z};

  // copy acceleration readings from LSM6::vector into an LIS3MDL::vector
  LIS3MDL::vector<int16_t> a = {imu.a.x, imu.a.y, imu.a.z};

  // subtract offset (average of min and max) from magnetometer readings
  temp_m.x -= ((int32_t)m_min.x + m_max.x) / 2;
  temp_m.y -= ((int32_t)m_min.y + m_max.y) / 2;
  temp_m.z -= ((int32_t)m_min.z + m_max.z) / 2;

  // compute E and N
  LIS3MDL::vector<float> E;
  LIS3MDL::vector<float> N;
  LIS3MDL::vector_cross(&temp_m, &a, &E);
  LIS3MDL::vector_normalize(&E);
  LIS3MDL::vector_cross(&a, &E, &N);
  LIS3MDL::vector_normalize(&N);

  // compute heading
  float heading = atan2(LIS3MDL::vector_dot(&E, &from), LIS3MDL::vector_dot(&N, &from)) * 180 / PI;
  if (heading < 0) heading += 360;
  return heading;
}

/*
Returns the angular difference in the horizontal plane between a
default vector (the +X axis) and north, in degrees.
*/
float computeHeading()
{
  return computeHeading((LIS3MDL::vector<int>){1, 0, 0});
}
