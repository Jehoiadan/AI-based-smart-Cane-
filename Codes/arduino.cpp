char command;

const int leftMotor = 5;
const int rightMotor = 6;

void setup()
{
    Serial.begin(9600);

    pinMode(leftMotor, OUTPUT);
    pinMode(rightMotor, OUTPUT);

    digitalWrite(leftMotor, LOW);
    digitalWrite(rightMotor, LOW);
}

void loop()
{
    if (Serial.available())
    {
        command = Serial.read();

        if (command == 'L')
        {
            digitalWrite(leftMotor, HIGH);
            digitalWrite(rightMotor, LOW);
        }

        else if (command == 'R')
        {
            digitalWrite(leftMotor, LOW);
            digitalWrite(rightMotor, HIGH);
        }

        else if (command == 'F')
        {
            digitalWrite(leftMotor, LOW);
            digitalWrite(rightMotor, LOW);
        }

        else if (command == 'N')
        {
            digitalWrite(leftMotor, HIGH);
            digitalWrite(rightMotor, HIGH);
        }
    }
}