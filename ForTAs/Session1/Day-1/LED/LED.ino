int led=13;
int sensor=3;
int a=1000;
void setup() 
{
pinMode(led, OUTPUT);  
a=10;
}

void loop() 
{

digitalWrite(led,HIGH);
delay(a);
digitalWrite(led,LOW);
delay(1000);
}
