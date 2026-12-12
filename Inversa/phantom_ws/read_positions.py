from dynamixel_sdk import PortHandler, PacketHandler, COMM_SUCCESS

PORT = "/dev/ttyUSB0"
BAUDRATE = 1000000
PROTOCOL = 1.0

# Sustituir por los IDs detectados en el escaner
IDS = [1, 2, 3, 4, 5]

port = PortHandler(PORT)
packet = PacketHandler(PROTOCOL)

if not port.openPort():
    raise RuntimeError("No se pudo abrir el puerto")

try:
    if not port.setBaudRate(BAUDRATE):
        raise RuntimeError("Error configurando baudrate")

    print("LECTURA DE POSICIONES ACTUALES")
    print("-" * 55)

    for motor_id in IDS:

        position, comm, error = packet.read2ByteTxRx(
            port, motor_id, 36
        )

        if comm != COMM_SUCCESS or error != 0:
            print(f"ID {motor_id}: Error de lectura")
            continue

        torque, comm_t, error_t = packet.read1ByteTxRx(
            port, motor_id, 24
        )

        angle = (position - 512) * 300.0 / 1023.0

        if comm_t == COMM_SUCCESS and error_t == 0:
            torque_status = str(torque)
        else:
            torque_status = "Desconocido"

        print(
            f"ID: {motor_id} | "
            f"RAW: {position} | "
            f"Angulo: {angle:.2f} grados | "
            f"Torque: {torque_status}"
        )

finally:
    port.closePort()