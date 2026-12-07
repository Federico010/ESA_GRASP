import smbus
import time


# Function to check if the sensor is connected
def is_sensor_connected(address=0x40):
    try:
        # Read a register from the sensor
        bus = smbus.SMBus(1)  # I2C interface
        val = bus.read_word_data(address, 0x02)  # Read the REG_BUS_VOLTAGE register
        return True  # If reading is successful, the sensor is connected
    except Exception as e:
        print(f"Error during sensor check: {e}")
        return False  # If reading fails, the sensor is not connected


# Class for monitoring battery consumption
class BatteryMonitor:
    def __init__(self, dt=0.025):
        self.dt = dt
        self.total_consumption = 0
        self.INA226_ADDRESS = 0x40  # I2C Address of the sensor
        self.prev_time = time.time()

        # Verify if the sensor is connected and initialize
        if is_sensor_connected(self.INA226_ADDRESS):
            print("🔋 Sensor connected, initializing I2C communication")
            self.sensor_connected = True

            # Initialize I2C
            self.bus = smbus.SMBus(1)

            # Variables for the sensor
            self.REG_CONFIG = 0x00
            self.REG_SHUNT_VOLTAGE = 0x01
            self.REG_BUS_VOLTAGE = 0x02
            self.REG_POWER = 0x03
            self.REG_CURRENT = 0x04
            self.REG_CALIBRATION = 0x05

            # Calibration (depends on the shunt resistor value)
            self.Rsh = 0.01
            self.Current = 10
            self.CurrentLSB = self.Current / (2 ** 15)
            self.CALIBRATION_VALUE = int(0.00512 / (self.CurrentLSB * self.Rsh)) + 1

            # Initialization sensor
            self.write_register(self.REG_CALIBRATION, self.CALIBRATION_VALUE)
        else:
            self.sensor_connected = False
            print("🔋 Sensor NOT connected, skipping I2C read and initialization")

    def write_register(self, reg, value):
        if self.sensor_connected:
            self.bus.write_word_data(self.INA226_ADDRESS, reg, ((value & 0xFF) << 8) | ((value >> 8) & 0xFF))

    def read_register(self, reg):
        if self.sensor_connected:
            val = self.bus.read_word_data(self.INA226_ADDRESS, reg)
            return ((val & 0xFF) << 8) | ((val >> 8) & 0xFF)
        else:
            return None

    def get_battery_data(self):
        if not self.sensor_connected:
            return None, None

        # Calculate elapsed time
        current_time = time.time()
        delta_time = current_time - self.prev_time
        if delta_time >= self.dt:
            bus_voltage = self.read_register(self.REG_BUS_VOLTAGE) * 1.25 / 1000  # V
            current = self.read_register(self.REG_CURRENT) * self.CurrentLSB  # A
            power = self.read_register(self.REG_POWER) * 25 * self.CurrentLSB  # W

            # Calculate instantaneous consumption and accumulate
            self.total_consumption += power * delta_time / 3600  # Energy in Wh

            # Update reference time
            self.prev_time = current_time

            # Return collected data
            return power, self.total_consumption
        return None, None