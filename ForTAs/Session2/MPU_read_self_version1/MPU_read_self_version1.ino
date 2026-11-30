#include <Wire.h>
const int MPU_ADDR = 0x68;
int16_t ax, ay, az, gx, gy, gz, gxc, gyc, gzc ;
float axg, ayg, azg, axm, aym, azm, gxds, gyds, gzds, gbx, gby, gbz;
int i;
long sumX, sumY, sumZ;


void setup() {
  // put your setup code here, to run once:
  Serial.begin(9600);

  //Initialize MPU6050 --> setup
  Wire.begin();
  Wire.setClock(100000);

  //Wake up the MPU6050 --> setup
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B);
  Wire.write(0);
  Wire.endTransmission(true);

  delay(1000);

  //Calibrate the gyros --> setup
    //Set bias value
    gbx = 0; gby = 0; gbz = 0;
    sumX = 0; sumY = 0; sumZ = 0;

    //Read gyro values for 500 samples
    for (i=0; i<500; i++){
        Wire.beginTransmission(MPU_ADDR);
        Wire.write(0x43);
        Wire.requestFrom(MPU_ADDR, 6, true);
        gxc = (Wire.read() << 8) | Wire.read();
        gyc = (Wire.read() << 8) | Wire.read();
        gzc = (Wire.read() << 8) | Wire.read();
        sumX += gxc;
        sumY += gyc;
        sumZ += gzc;

    }

    //take average of 500 values--> bias
    gbx = (sumX/500) / 131;
    gby = (sumY/500) / 131;
    gbz = (sumZ/500) / 131;

    
}

void loop() {
  // put your main code here, to run repeatedly:

  
  //Read Accelerometer --> loop

  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  Wire.endTransmission(false);
  Wire.requestFrom(MPU_ADDR, 14, true);
  

  ax= (Wire.read() << 8) | Wire.read();
  ay= (Wire.read() << 8) | Wire.read();
  az= (Wire.read() << 8) | Wire.read();

  Wire.read();
  Wire.read();

  gx= (Wire.read() << 8) | Wire.read();
  gy= (Wire.read() << 8) | Wire.read();
  gz= (Wire.read() << 8) | Wire.read();


  axg= (float)ax/16384;
  ayg= (float)ay/16384;
  azg= (float)az/16384;

  gxds= (float)gx/131 - gbx;
  gyds= (float)gy/131 - gby;
  gzds= (float)gz/131 - gbz;

  axm = axg * 9.8;
  aym = ayg * 9.8;
  azm = azg * 9.8;

    //Print data --> loop

  Serial.print(axm);
  Serial.print(",");
  Serial.print(aym);
  Serial.print(",");
  Serial.print(azm);
  Serial.print(",");
  Serial.print(gxds);
  Serial.print(",");
  Serial.print(gyds);
  Serial.print(",");
  Serial.println(gzds);
  delay(200);

}
