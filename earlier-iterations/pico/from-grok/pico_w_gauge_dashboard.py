# Source: Grok conversation "Analog Fuel Gauge Web Interface" [Grok conversation URL removed]
# Latest/longest of 4 code versions in that chat. Set essid and password in ap.config before running.
import network
import socket
import time
from machine import ADC, Pin
import uasyncio as asyncio

# ADC pin configuration
fuel_left = ADC(Pin(26))         # GP26 - Fuel Left
fuel_right = ADC(Pin(22))        # GP22 - Fuel Right (moved from GP27)
water_temp = ADC(Pin(28))        # GP28 - Water Temp
tachometer = ADC(Pin(23))        # GP23 - Tachometer (moved from GP29)
system_voltage = ADC(4)          # ADC4 (VSYS/3) - System Voltage
oil_pressure = ADC(Pin(27))      # GP27 - Oil Pressure (reassigned from Fuel Right)
trans_pressure = ADC(Pin(29))    # GP29 - Transmission Pressure (reassigned from Tachometer)

# Global variable for engine hours
engine_hours = 0.0
last_check_time = time.ticks_ms()

# Configure Pico as Access Point
ap = network.WLAN(network.AP_IF)
ap.active(True)
ap.config(essid='CHANGE_ME', password='CHANGE_ME')  # Network name: CHANGE_ME, Password: CHANGE_ME

# Wait for AP to be active
time.sleep(2)
print("Access Point created")
print("IP Address:", ap.ifconfig()[0])

# HTML template with SVG gauges
def generate_html(f_left, f_right, w_temp, tach, sys_volt, eng_time, hours, oil_press, trans_press):
    html = (
        '<!DOCTYPE html>'
        '<html>'
        '<head>'
        '<title>Pico Gauge Dashboard</title>'
        '<meta name="viewport" content="width=device-width, initial-scale=1">'
        '<style>'
        'body { font-family: Arial; text-align: center; margin: 0; padding: 10px; }'
        '.container { display: flex; flex-wrap: wrap; justify-content: center; max-width: 100%; }'
        '.gauge-container { flex: 1 1 120px; margin: 5px; min-width: 120px; max-width: 150px; }'
        'h1 { font-size: 24px; margin: 10px 0; }'
        'h3 { font-size: 14px; margin: 5px 0; }'
        '</style>'
        '</head>'
        '<body>'
        '<h1>Pico 2W Gauge Dashboard</h1>'
        '<div class="container">'
        '<div class="gauge-container"><h3>Fuel Left</h3>' + create_gauge(f_left, 0, 26.4, "gal") + '</div>'
        '<div class="gauge-container"><h3>Fuel Right</h3>' + create_gauge(f_right, 0, 26.4, "gal") + '</div>'
        '<div class="gauge-container"><h3>Water Temp</h3>' + create_gauge(w_temp, 32, 248, "°F") + '</div>'
        '<div class="gauge-container"><h3>Tachometer</h3>' + create_gauge(tach, 0, 8000, "RPM") + '</div>'
        '<div class="gauge-container"><h3>System Voltage</h3>' + create_gauge(sys_volt, 0, 15, "V") + '</div>'
        '<div class="gauge-container"><h3>EngineTime</h3>' + create_gauge(eng_time, 0, 1000, "hrs") + '</div>'
        '<div class="gauge-container"><h3>Engine Hours</h3>' + create_gauge(hours, 0, 1000, "hrs") + '</div>'
        '<div class="gauge-container"><h3>Oil Pressure</h3>' + create_gauge(oil_press, 0, 10, "bar") + '</div>'
        '<div class="gauge-container"><h3>Trans Pressure</h3>' + create_gauge(trans_press, 0, 20, "bar") + '</div>'
        '</div>'
        '<script>'
        'setTimeout(function() { location.reload(); }, 250);'  # 0.25 seconds
        '</script>'
        '</body>'
        '</html>'
    )
    return html

# Create SVG gauge (scaled down)
def create_gauge(value, min_val, max_val, unit):
    dash_offset = 125.6 * (1 - (value - min_val) / (max_val - min_val))
    svg = (
        '<svg width="120" height="100">'
        '<circle cx="60" cy="60" r="50" fill="none" stroke="#ddd" stroke-width="12"/>'
        '<circle cx="60" cy="60" r="50" fill="none" stroke="#2196F3" stroke-width="12" '
        f'stroke-dasharray="125.6" stroke-dashoffset="{dash_offset}" '
        'transform="rotate(-90 60 60)"/>'
        f'<text x="60" y="65" text-anchor="middle" font-size="20">{value:.1f} {unit}</text>'
        f'<text x="60" y="85" text-anchor="middle" font-size="10">{min_val} - {max_val}</text>'
        '</svg>'
    )
    return svg

# Read sensor values and convert to meaningful units
def read_sensors():
    global engine_hours
    global last_check_time
    
    f_left_liters = (fuel_left.read_u16() / 65535) * 100    # 0-100L
    f_left = f_left_liters * 0.264172                       # Convert to 0-26.4 gallons
    f_right_liters = (fuel_right.read_u16() / 65535) * 100  # 0-100L
    f_right = f_right_liters * 0.264172                     # Convert to 0-26.4 gallons
    w_temp_c = (water_temp.read_u16() / 65535) * 120        # 0-120°C
    w_temp = (w_temp_c * 9 / 5) + 32                        # Convert to Fahrenheit
    tach = (tachometer.read_u16() / 65535) * 8000           # 0-8000 RPM
    sys_v_raw = system_voltage.read_u16() * (3.3 / 65535)
    sys_volt = sys_v_raw * 3                                 # System Voltage 0-15V
    oil_press = (oil_pressure.read_u16() / 65535) * 10      # 0-10 bar
    trans_press = (trans_pressure.read_u16() / 65535) * 20  # 0-20 bar
    
    current_time = time.ticks_ms()
    if tach > 0:  # Engine is running if RPM > 0
        elapsed_ms = time.ticks_diff(current_time, last_check_time)
        engine_hours += elapsed_ms / (1000 * 3600)           # Convert ms to hours
    last_check_time = current_time
    eng_time = engine_hours  # EngineTime is the same as Engine Hours for this example
    
    return f_left, f_right, w_temp, tach, sys_volt, eng_time, engine_hours, oil_press, trans_press

# Web server handler
async def serve_client(reader, writer):
    try:
        request = await reader.read(100)
        if request:
            values = read_sensors()
            html = generate_html(*values)
            writer.write('HTTP/1.0 200 OK\r\nContent-type: text/html\r\n\r\n')
            writer.write(html)
            await writer.drain()
    except Exception as e:
        print("Error in serve_client:", e)
    finally:
        await writer.aclose()

# Main async loop
async def main():
    print("Starting server...")
    server = await asyncio.start_server(serve_client, "0.0.0.0", 80)
    print("Web server running on port 80")
    
    # Keep the server running
    while True:
        await asyncio.sleep(1)  # Keep the event loop alive

# Start the server
try:
    asyncio.run(main())
except KeyboardInterrupt:
    print("Server stopped")
    ap.active(False)  # Turn off AP on exit
