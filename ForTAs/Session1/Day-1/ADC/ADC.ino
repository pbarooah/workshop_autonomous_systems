int sensor = A0;
void setup() 
{
Serial.begin(9600);  // put your setup code here, to run once:

}

void loop() 
{
  // put your main code here, to run repeatedly:
 int bitvalue= analogRead(sensor);
 float voltage= bitvalue*4.9;
 int lumen=map(voltage, 5000, 0, 0, 4000);
 Serial.print(lumen);
 Serial.println("Lumen");

 delay(1000);
}
