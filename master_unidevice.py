
"""
Secure Modbus TCP Master for Coils and Holding Registers.
This script is designed to communicate with a Modbus slave (e.g., ESP32)
and provides robust error handling, automatic reconnection, and logging.
It focuses only on coils (discrete outputs) and holding registers (16-bit words).
"""

import time
import logging
from logging.handlers import RotatingFileHandler
from pymodbus.client import ModbusTcpClient
from pymodbus.exceptions import ModbusException, ConnectionException
from pymodbus.pdu import ExceptionResponse

# ========== CONFIGURATION ==========
SLAVE_IP = ""      # IP address of the Modbus slave 
SLAVE_PORT = 502               # Default Modbus TCP port
TIMEOUT = 10                       # Connection timeout in seconds
CONN_RETRIES = 3                  # Number of connection attempts
OP_RETRIES = 3                    # Number of operation retries
BACKOFF_FACTOR = 2                # Exponential backoff multiplier

# Modbus addresses (1-based as per protocol)
# Coils (discrete outputs)
ON_COIL = 1 
ROBOT_COIL=2


COIL_TEST = 4                      # Example: test coil (read/write)
COIL_MOTOR = 2                     # Example: motor control coil
COIL_VALVE = 3                     # Example: valve control coil
# Holding registers (16-bit)
HOLDING_SPEED = 1                  # Example: motor speed setpoint
HOLDING_POSITION = 2                # Example: valve position setpoint

# (Add more coils/holding registers as needed, following the same pattern)

# ========== LOGGING CONFIGURATION ==========
# Rotating file handler: max 5MB, keep 3 backups
log_handler = RotatingFileHandler('modbus_master.log', maxBytes=5*1024*1024, backupCount=3)
logging.basicConfig(
    level=logging.INFO,
    format='%(asctime)s - %(levelname)s - %(message)s',
    handlers=[log_handler, logging.StreamHandler()]
)
logger = logging.getLogger(__name__)

# ========== SECURE MODBUS MASTER CLASS ==========
class SecureModbusMaster:
    """
    A robust Modbus TCP master with automatic reconnection, retries,
    and verification of write operations.
    Supports coils and holding registers only.
    """

    def __init__(self, host, port):
        """
        Initialize the master and attempt to connect.
        :param host: IP address of the Modbus slave
        :param port: Port number (usually 502)
        """
        self.host = host
        self.port = port
        self.client = None
        self.connected = False
        self._connect()

    def _connect(self):
        """
        Establish connection with exponential backoff retries.
        Logs success or failure.
        """
        for attempt in range(1, CONN_RETRIES + 1):
            try:
                logger.info(f"Connecting to {self.host}:{self.port} (attempt {attempt})")
                self.client = ModbusTcpClient(
                    self.host,
                    port=self.port,
                    timeout=TIMEOUT,
                    retries=3  # internal pymodbus retries
                )
                if self.client.connect():
                    logger.info("Connection established")
                    self.connected = True
                    return True
                else:
                    logger.warning(f"Connection failed on attempt {attempt}")
            except Exception as e:
                logger.error(f"Connection exception: {e}")

            # Exponential backoff before next attempt
            time.sleep(BACKOFF_FACTOR ** attempt)

        logger.critical("Could not connect after multiple attempts")
        self.connected = False
        return False

    def _reconnect_if_needed(self):
        """
        Check if the socket is still open; if not, try to reconnect.
        Returns True if connected (or reconnected), False otherwise.
        """
        if not self.connected or not self.client or not self.client.is_socket_open():
            logger.warning("Connection lost, attempting to reconnect")
            return self._connect()
        return True

    def _execute_modbus_operation(self, operation, *args, **kwargs):
        """
        Execute a Modbus operation (read/write) with retries and error handling.
        :param operation: The pymodbus method to call (e.g., client.read_coils)
        :param args: Positional arguments for the operation
        :param kwargs: Keyword arguments for the operation
        :return: The result object if successful, None otherwise
        """
        # Ensure we have a working connection
        if not self._reconnect_if_needed():
            return None

        for attempt in range(1, OP_RETRIES + 1):
            try:
                result = operation(*args, **kwargs)

                # Check for Modbus exception response
                if isinstance(result, ExceptionResponse):
                    logger.error(f"Modbus exception: code {result.exception_code}")
                    return None
                # Check for general error flag
                if hasattr(result, 'isError') and result.isError():
                    logger.error(f"Modbus operation error: {result}")
                    return None

                # Success
                return result

            except (ModbusException, ConnectionException, OSError) as e:
                logger.warning(f"Communication error (attempt {attempt}): {e}")
                if attempt == OP_RETRIES:
                    logger.error("Max retries reached, operation failed")
                    self.connected = False  # Mark connection as dead
                    return None
                time.sleep(BACKOFF_FACTOR ** attempt)
            except Exception as e:
                logger.error(f"Unexpected error: {e}", exc_info=True)
                return None

    # ----- Public methods for coils -----
    def read_coil(self, address):
        """
        Read a single coil.
        :param address: Coil address (1-based)
        :return: Boolean value (True=ON, False=OFF) or None if failed
        """
        result = self._execute_modbus_operation(self.client.read_coils, address)
        if result and hasattr(result, 'bits'):
            return result.bits[0]
        return None

    def write_coil(self, address, value):
        """
        Write a single coil and verify by reading back.
        :param address: Coil address (1-based)
        :param value: Boolean (True/False)
        :return: True if write and verification succeeded, False otherwise
        """
        result = self._execute_modbus_operation(self.client.write_coil, address, value)
        if result is not None:
            # Short delay to let the slave update
            time.sleep(0.2)
            # Verify by reading back
            read_back = self.read_coil(address)
            if read_back == value:
                logger.info(f"Coil {address} written and verified: {value}")
                return True
            else:
                logger.error(f"Verification failed: coil {address} = {read_back} (expected {value})")
        return False

    # ----- Public methods for holding registers -----
    def read_holding(self, address):
        """
        Read a single holding register.
        :param address: Holding register address (1-based)
        :return: Integer value (0-65535) or None if failed
        """
        result = self._execute_modbus_operation(self.client.read_holding_registers, address, 1)
        if result and hasattr(result, 'registers'):
            return result.registers[0]
        return None

    def write_holding(self, address, value):
        """
        Write a single holding register and verify by reading back.
        :param address: Holding register address (1-based)
        :param value: Integer (0-65535)
        :return: True if write and verification succeeded, False otherwise
        """
        result = self._execute_modbus_operation(self.client.write_register, address, value)
        if result is not None:
            time.sleep(0.2)
            read_back = self.read_holding(address)
            if read_back == value:
                logger.info(f"Holding register {address} written and verified: {value}")
                return True
            else:
                logger.error(f"Verification failed: holding {address} = {read_back} (expected {value})")
        return False

    # ----- Utility methods -----
    def close(self):
        """Close the Modbus connection gracefully."""
        if self.client:
            self.client.close()
            logger.info("Connection closed")

# ========== EXAMPLE USAGE AND TEST SEQUENCE ==========
def run_test_sequence(master):
    """
    A simple test sequence to verify communication with the slave.
    It reads/writes coils and holding registers as defined in the configuration.
    """
    logger.info("=== STARTING TEST SEQUENCE ===")

    # ---- Coils test ----
    # Read initial state of test coil
    coil_val = master.read_coil(COIL_TEST)
    logger.info(f"Initial coil {COIL_TEST} = {coil_val}")

    # Write True to test coil and verify
    master.write_coil(COIL_TEST, True)
    # Write False to test coil and verify
    master.write_coil(COIL_TEST, False)

    # Write to motor coil and valve coil (example)
    master.write_coil(COIL_MOTOR, True)
    master.write_coil(COIL_VALVE, False)

    # ---- Holding registers test ----
    # Read initial speed setpoint
    speed = master.read_holding(HOLDING_SPEED)
    logger.info(f"Initial holding {HOLDING_SPEED} = {speed}")

    # Write new speed (e.g., 1500) and verify
    master.write_holding(HOLDING_SPEED, 1500)

    # Write position to another holding register (commented example)
    # master.write_holding(HOLDING_POSITION, 250)

    logger.info("=== TEST SEQUENCE COMPLETED ===\n")

def continuous_monitoring(master):
    """
    Example of a continuous loop that monitors a coil and acts accordingly.
    This mimics a real-world scenario: e.g., when a robot finishes (coil TEST becomes True),
    we set motor coil ON.
    """
    logger.info("Starting continuous monitoring loop (Ctrl+C to stop)")
    last_coil_state = None

    try:
        while True:
            # Read the test coil (simulate signal from robot)
            current_state = master.read_coil(COIL_TEST)
            if current_state is not None and current_state != last_coil_state:
                logger.info(f"Coil {COIL_TEST} changed to {current_state}")
                last_coil_state = current_state

                # If coil is True, turn on motor; if False, turn off motor
                if current_state:
                    master.write_coil(COIL_MOTOR, True)
                else:
                    master.write_coil(COIL_MOTOR, False)

            # Optionally read a holding register periodically (e.g., for logging)
            # speed = master.read_holding(HOLDING_SPEED)
            # if speed is not None:
            #     logger.debug(f"Current speed setpoint: {speed}")

            time.sleep(1)  # Adjust polling rate as needed
    except KeyboardInterrupt:
        logger.info("Monitoring loop stopped by user")

# ========== MAIN ENTRY POINT ==========
if __name__ == "__main__":
    import sys

    master = None
    try:
        # Create the master instance (automatically connects)
        master = SecureModbusMaster(SLAVE_IP, SLAVE_PORT)

        # Check if connection succeeded
        if not master.connected:
            logger.critical("Cannot proceed without connection. Exiting.")
            sys.exit(1)

        # Run a quick test sequence to verify basic functionality
        #run_test_sequence(master)

        # Start continuous monitoring (comment out if not needed)
        #continuous_monitoring(master)
        print("ON--")
        master.write_coil(ROBOT_COIL,1
        )
        print("Registro escrito")
        print("LISTO")
        print("ROBOT--")
        #master.write_coil(ROBOT_COIL,0)
        print("LISTO")

    except KeyboardInterrupt:
        logger.info("Program interrupted by user")
    except Exception as e:
        logger.critical(f"Fatal error: {e}", exc_info=True)
    finally:
        if master:
            master.close()
        logger.info("Program terminated")
