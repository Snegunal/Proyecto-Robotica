from dynamixel_sdk import PortHandler, PacketHandler, COMM_SUCCESS

port = PortHandler("/dev/ttyUSB0")
packet = PacketHandler(1.0)

if not port.openPort():
    raise RuntimeError("No se pudo abrir el puerto")

def read_register(motor_id, address):
    value, comm, error = packet.read2ByteTxRx(
        port, motor_id, address
    )

    if comm != COMM_SUCCESS or error != 0:
        raise RuntimeError(
            f"Error leyendo ID {motor_id}, registro {address}"
        )

    return value

try:
    if not port.setBaudRate(1000000):
        raise RuntimeError("Error configurando baudrate")

    for motor_id in range(1, 6):

        current = read_register(motor_id, 36)
        goal = read_register(motor_id, 30)
        cw = read_register(motor_id, 6)
        ccw = read_register(motor_id, 8)
        speed = read_register(motor_id, 32)

        print(f"\nMotor ID: {motor_id}")
        print(f"Posicion actual: {current}")
        print(f"Posicion objetivo: {goal}")
        print(f"Limites: [{cw}, {ccw}]")
        print(f"Velocidad: {speed}")

finally:
    port.closePort()