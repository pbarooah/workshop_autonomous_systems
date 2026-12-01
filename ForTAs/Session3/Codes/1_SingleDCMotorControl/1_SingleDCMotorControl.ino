
// L298N - Single DC Motor Control

const int ENA = 9;
const int IN1 = 7;
const int IN2 = 6;

void setup()
{
    pinMode(ENA, OUTPUT);
    pinMode(IN1, OUTPUT);
    pinMode(IN2, OUTPUT);
}

void loop()
{
    // Direction 1
    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, LOW);

    // Speed control
    analogWrite(ENA, 150);

    delay(3000);

    // Stop
    analogWrite(ENA, 0);

    delay(1000);

    // Direction 2
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, HIGH);

    analogWrite(ENA, 150);

    delay(3000);

    // Stop
    analogWrite(ENA, 0);

    delay(1000);
}
