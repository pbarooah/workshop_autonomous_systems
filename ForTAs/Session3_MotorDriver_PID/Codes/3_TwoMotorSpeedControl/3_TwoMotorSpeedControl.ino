/* Code to show how to run both motors with varying speed
and print the value of the speed (pwm) command
Lesson: at pwm value lower than 40(ish), motors do not move at all*/

const int ENA = 5;
const int IN1 = 11;
const int IN2 = 10;

const int ENB = 6;
const int IN3 = 9;
const int IN4 = 8;

void setup()
{
    Serial.begin(9600);
    // for motor A
    pinMode(ENA, OUTPUT);
    pinMode(IN1, OUTPUT);
    pinMode(IN2, OUTPUT);

    // Set motor direction
    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, LOW);

        // for motor B
    pinMode(ENB, OUTPUT);
    pinMode(IN3, OUTPUT);
    pinMode(IN4, OUTPUT);

    // Set motor direction
    digitalWrite(IN3, HIGH);
    digitalWrite(IN4, LOW);

}

void loop()
{
    // Gradually increase speed: 100 to 250
    for (int pwm = 0; pwm <= 250; pwm += 15)
    {
        analogWrite(ENA, pwm);
        analogWrite(ENB, pwm);
        Serial.print("pwm command (max 255)= ");
        Serial.println(pwm);
        delay(500);
    }

    // Gradually decrease speed: 255 to 100
    for (int pwm = 250; pwm >= 0; pwm -= 15)
    {
        analogWrite(ENA, pwm);
        analogWrite(ENB, pwm);
        Serial.print("pwm command (max 255)= ");
        Serial.println(pwm);
        delay(500);
    }

}
