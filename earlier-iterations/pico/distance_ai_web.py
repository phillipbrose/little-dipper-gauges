import network
import socket
import time
from machine import Pin
import uasyncio as asyncio

# WiFi credentials
SSID = 'CHANGE_ME'  # Replace with your WiFi SSID
PASSWORD = 'CHANGE_ME'  # Replace with your WiFi password

# Pin definitions for first sensor
TRIG1 = Pin(21, Pin.OUT)
ECHO1 = Pin(22, Pin.IN)

# Pin definitions for second sensor
TRIG2 = Pin(24, Pin.OUT)
ECHO2 = Pin(25, Pin.IN)

# Function to measure distance from a sensor
def measure_distance(trigger, echo):
    # Ensure trigger is low
    trigger.low()
    time.sleep_us(2)
    
    # Send 10us pulse to trigger
    trigger.high()
    time.sleep_us(10)
    trigger.low()
    
    # Wait for echo to go high (timeout after 1 second)
    start_time = time.ticks_us()
    while echo.value() == 0:
        if time.ticks_diff(time.ticks_us(), start_time) > 1000000:  # 1s timeout
            return -1
    
    pulse_start = time.ticks_us()
    
    # Wait for echo to go low (timeout after 1 second)
    while echo.value() == 1:
        if time.ticks_diff(time.ticks_us(), pulse_start) > 1000000:  # 1s timeout
            return -1
    
    pulse_end = time.ticks_us()
    
    # Calculate distance in inches
    # Speed of sound = 343 m/s = 13503.9 inches/s
    # Divide by 2 since it's round trip
    pulse_duration = time.ticks_diff(pulse_end, pulse_start)
    distance = (pulse_duration * 13503.9) / (2 * 1000000)  # Convert to inches
    
    return distance

# Connect to WiFi
def connect_wifi():
    wlan = network.WLAN(network.STA_IF)
    wlan.active(True)
    wlan.connect(SSID, PASSWORD)
    
    # Wait for connection
    max_wait = 10
    while max_wait > 0:
        if wlan.status() < 0 or wlan.status() >= 3:
            break
        max_wait -= 1
        print('Waiting for connection...')
        time.sleep(1)
    
    if wlan.status() != 3:
        raise RuntimeError('Network connection failed')
    else:
        print('Connected')
        status = wlan.ifconfig()
        print('IP address:', status[0])
        return status[0]

# HTML template for the webpage
def webpage(distance1, distance2):
    html = f"""
    <!DOCTYPE html>
    <html>
    <head>
        <title>Pico W Distance Monitor</title>
        <meta http-equiv="refresh" content="2">  <!-- Refresh every 2 seconds -->
    </head>
    <body>
        <h1>Ultrasonic Distance Measurements</h1>
        <p>Sensor 1 (Pins 21-22): {distance1:.1f} inches</p>
        <p>Sensor 2 (Pins 24-25): {distance2:.1f} inches</p>
    </body>
    </html>
    """
    return html

# Async function to handle web server
async def serve_client(reader, writer):
    request = await reader.read(100)
    distance1 = measure_distance(TRIG1, ECHO1)
    distance2 = measure_distance(TRIG2, ECHO2)
    
    response = webpage(distance1 if distance1 != -1 else "Error",
                      distance2 if distance2 != -1 else "Error")
    
    writer.write('HTTP/1.0 200 OK\r\nContent-type: text/html\r\n\r\n')
    writer.write(response)
    await writer.drain()
    await writer.wait_closed()

# Main function
async def main():
    try:
        ip = connect_wifi()
        addr = socket.getaddrinfo(ip, 80)[0][-1]
        
        s = socket.socket()
        s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        s.bind(addr)
        s.listen(5)
        
        print('Web server running on http://', ip, ':80')
        
        while True:
            client_reader, client_writer = await asyncio.open_connection(*await s.accept())
            asyncio.create_task(serve_client(client_reader, client_writer))
            await asyncio.sleep(0.1)
            
    except Exception as e:
        print('Error:', e)

# Start the program
try:
    asyncio.run(main())
except KeyboardInterrupt:
    print('Stopped by user')
finally:
    asyncio.new_event_loop()  # Reset event loop