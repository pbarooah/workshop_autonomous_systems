
const int ENA = 9;
const int IN1 = 7;
const int IN2 = 6;

void setup()
{
    pinMode(ENA, OUTPUT);
    pinMode(IN1, OUTPUT);
    pinMode(IN2, OUTPUT);

    // Set motor direction
    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, LOW);
}

void loop()
{
    // Gradually increase speed: 100 to 255
    for (int pwm = 100; pwm <= 250; pwm += 15)
    {
        analogWrite(ENA, pwm);
        delay(200);
    }

    // Gradually decrease speed: 255 to 100
    for (int pwm = 250; pwm >= 100; pwm -= 15)
    {
        analogWrite(ENA, pwm);
        delay(200);
    }
}
