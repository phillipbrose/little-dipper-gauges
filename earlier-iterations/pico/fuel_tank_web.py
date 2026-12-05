import machine
import network
import socket
import time

# Wi-Fi credentials
SSID = "CHANGE_ME"
PASSWORD = "CHANGE_ME"

# Set up ADC on GP26 (ADC0)
adc = machine.ADC(26)

# Connect to Wi-Fi
wlan = network.WLAN(network.STA_IF)
wlan.active(True)
wlan.connect(SSID, PASSWORD)
print(wlan.ifconfig())

# Wait for connection
while not wlan.isconnected():
    time.sleep(1)
print("Connected to Wi-Fi. IP:", wlan.ifconfig()[0])

# Function to read fuel level
def get_fuel_level():
    # Read ADC value (0-65535 for 16-bit reading in MicroPython)
    adc_value = adc.read_u16()
    # Convert to voltage (0-3.3V range)
    voltage = (adc_value / 65535) * 3.3
print("voltage is", voltage)
    # Map voltage to percentage (assuming 1.58V = 0%, 2.85V = 100%)
    if voltage < 1.58:
        percentage = 0
    elif voltage > 2.85:
        percentage = 100
    else:
        percentage = ((voltage - 1.58) / (2.85 - 1.58)) * 100
    return round(percentage, 1)

# Simple HTML page
def webpage(fuel_level):
    html = f"""<!DOCTYPE html>
<html>
<head><title>Fuel Level</title></head>
<body>
<h1>Fuel Level: {fuel_level}%</h1>
<p>Refresh to update.</p>
</body>
</html>"""
    return html

# Set up web server
addr = socket.getaddrinfo("0.0.0.0", 80)[0][-1]
s = socket.socket()
s.bind(addr)
s.listen(1)

print("Web server running on", wlan.ifconfig()[0])

# Main loop
while True:
    conn, addr = s.accept()
    print("Connection from", addr)
    request = conn.recv(1024)
    fuel_level = get_fuel_level()
    response = webpage(fuel_level)
    conn.send("HTTP/1.1 200 OK\n")
    conn.send("Content-Type: text/html\n")
    conn.send("Connection: close\n\n")
    conn.sendall(response)
    conn.close()