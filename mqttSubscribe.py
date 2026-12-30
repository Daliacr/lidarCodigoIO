import matplotlib
matplotlib.use('TkAgg')  # Fuerza ventana externa en VS Code
import matplotlib.pyplot as plt
import paho.mqtt.client as mqtt
import numpy as np
import json
import laspy

#----------------Configuración MQTT-------
MQTT_BROKER = "localhost"
MQTT_PORT = 1883
MQTT_USER = "user"
MQTT_PASSWORD = "password"
MQTT_TOPIC = "Lidar/Distance"
#------------------------------------------



#Iniciamos los vectores de coordenadas
X = np.zeros((181* 181))
Y = np.zeros((181* 181))
Z = np.zeros((181* 181))

barrido_listo = False

# Función para conectar al broker
def on_connect(client, userdata, flags, reason_code, properties=None):
    print(f"Conectado al broker con código: {reason_code}")
    client.subscribe(MQTT_TOPIC)
    print(f"Suscrito a: {MQTT_TOPIC} ... Esperando datos...\n")

# Función para manejar los mensajes recibidos
def on_message(client, userdata, msg):
    global X, Y, Z, barrido_listo
    try:
        # Decodificar el mensaje de bytes a texto (String)
        payload_texto = msg.payload.decode('utf-8')

     
        datos = json.loads(payload_texto)
        phi = datos.get("phi")
        distances = datos.get("distances", [])

        # Validar que phi esté en rango y que lleguen 181 distancias (theta de 0 a 180)
        if phi is not None and 0 <= int(phi) <= 180 and len(distances) == 181:
            phi = int(phi)
            if phi % 2 == 0:
                for i in range(181):
                    theta = i
                    r = distances[i]
                    # Convertir coordenadas esféricas a cartesianas
                    X[phi * 181 + theta] = r * np.sin(np.deg2rad(phi)) * np.cos(np.deg2rad(theta))
                    Y[phi * 181 + theta] = r * np.sin(np.deg2rad(phi)) * np.sin(np.deg2rad(theta))
                    Z[phi * 181 + theta] = r * np.cos(np.deg2rad(phi))

                print(f"Guardado phi={phi}° con {len(distances)} distancias.")
            else:
                if phi % 2 != 0:
                    distances = distances[::-1]  
                    for i in range(181):
                        theta = i
                        r = distances[i]
                        # Convertir coordenadas esféricas a cartesianas
                        X[phi * 181 + theta] = r * np.sin(np.deg2rad(theta)) * np.cos(np.deg2rad(phi))
                        Y[phi * 181 + theta] = r * np.sin(np.deg2rad(theta)) * np.sin(np.deg2rad(phi))
                        Z[phi * 181 + theta] = r * np.cos(np.deg2rad(theta))
                #matriz_distancias[theta] = np.array(distances, dtype=float)

                print(f"Guardado phi={phi}° con {len(distances)} distancias.")

            # Cuando llega el ángulo final (180), pausamos loop_forever() para poder dibujar
            if phi == 180:
                barrido_listo = True
                client.disconnect()
        else:
            print(f" Mensaje ignorado: phi={phi}, cantidad de distancias={len(distances)}")

    except json.JSONDecodeError:
        print("Error: El mensaje recibido no es un JSON válido.")
        print("Mensaje bruto:", msg.payload)

def archivo_las(X, Y, Z):
     # 1. Crear la cabecera definiendo escala (1 cm = 0.01 m) y origen
    header = laspy.LasHeader(point_format=3, version="1.2")
    header.scales = np.array([0.01, 0.01, 0.01])
    header.offsets = np.array([0.0, 0.0, 0.0])

    # 2. Crear el objeto LAS y asignar los arrays APLANADOS (.ravel())
    las_file = laspy.LasData(header)
    las_file.x = X
    las_file.y = Y
    las_file.z = Z

    # 3. Guardar el archivo
    las_file.write("nube_puntos.las")
    print("Archivo nube_puntos.las guardado correctamente.")

# Definir el cliente
cliente = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)
cliente.on_connect = on_connect
cliente.on_message = on_message

# Mantener el script corriendo y escuchando indefinidamente
while True:
    try:
        barrido_listo = False
        print(f"Intentando conectar a {MQTT_BROKER}:{MQTT_PORT}...")
        cliente.connect(MQTT_BROKER, MQTT_PORT, 60)

        # Escucha hasta que llega theta == 180 y se llama a client.disconnect()
        cliente.loop_forever()

        if barrido_listo:
            print("\nBarrido completo (0° a 180°). Creando Archivo LAS")
            archivo_las(X, Y, Z)

    except KeyboardInterrupt:
        print("\nDesconectando...")
        cliente.disconnect()
        break
