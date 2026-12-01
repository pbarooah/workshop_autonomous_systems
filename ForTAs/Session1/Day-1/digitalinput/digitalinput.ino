int led=13;
int switch1=2;
void setup() 
{
pinMode(led, OUTPUT);
pinMode(switch1, INPUT);
}

void loop() {
  // put your main code here, to run repeatedly:
int status = digitalRead(switch1);
if(status== HIGH)
{
  digitalWrite(led, HIGH);
  delay(100);
}
else
{
  digitalWrite(led, LOW);
  delay(100);
}
}
