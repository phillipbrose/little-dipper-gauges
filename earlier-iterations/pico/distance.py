import machine  # Import machine module for hardware control
import time  # Import time module for delays

# Define pin numbers for ultrasonic sensor's TRIG and ECHO pins for Left Tank
TRIG = machine.Pin(17, machine.Pin.OUT)  # TRIG pin set as output
ECHO = machine.Pin(16, machine.Pin.IN)  # ECHO pin set as input

def distance():
    # Function to calculate distance in centimeters
    TRIG.low()  # Set TRIG low
    time.sleep_us(2)  # Wait for 2 microseconds
    TRIG.high()  # Set TRIG high
    time.sleep_us(10)  # Wait for 10 microseconds
    TRIG.low()  # Set TRIG low again

    # Wait for ECHO pin to go high
    while not ECHO.value():
        pass

    time1 = time.ticks_us()  # Record time when ECHO goes high

    # Wait for ECHO pin to go low
    while ECHO.value():
        pass

    time2 = time.ticks_us()  # Record time when ECHO goes low

    # Calculate the duration of the ECHO pin being high
    during = time.ticks_diff(time2, time1)

    # Return the calculated distance (using speed of sound)
    return during * 340 / 2 / 10000  # Distance in centimeters

# Define pin numbers for ultrasonic sensor's TRIG and ECHO pins for right Tank
TRIG1 = machine.Pin(19, machine.Pin.OUT)  # TRIG pin set as output
ECHO1 = machine.Pin(18, machine.Pin.IN)  # ECHO pin set as input

def distance2():
    # Function to calculate distance in centimeters
    TRIG1.low()  # Set TRIG low
    time.sleep_us(2)  # Wait for 2 microseconds
    TRIG1.high()  # Set TRIG high
    time.sleep_us(10)  # Wait for 10 microseconds
    TRIG1.low()  # Set TRIG low again

    # Wait for ECHO pin to go high
    while not ECHO1.value():
        pass

    time11 = time.ticks_us()  # Record time when ECHO goes high

    # Wait for ECHO pin to go low
    while ECHO.value():
        pass

    time21 = time.ticks_us()  # Record time when ECHO goes low

    # Calculate the duration of the ECHO pin being high
    during = time.ticks_diff(time21, time11)

    # Return the calculated distance (using speed of sound)
    return during * 340 / 2 / 10000  # Distance in centimeters

    
# Main loop
while True:
    dis = distance()  # Get distance from sensor
    print("Distance Left: %.2f cm" % dis)  # Print distance
# dis = distance2()  # Get distance from second sensor
    print("Distance Right: %.2f cm" % dis)  # Print distance
    time.sleep_ms(1000)  # Wait for 300 milliseconds before next measurement
    
    