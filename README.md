# QAV250: puente Switch ↔ Pixhawk

Programa para la laptop que conecta la app QAV250 del Nintendo Switch con la Pixhawk 6C (PX4) del dron.

```
Joy-Con → Switch (app QAV250) ──USB-C──> laptop (este puente) ──USB──> Pixhawk 6C
```

## Instalar (Ubuntu 22.04 o 24.04)

Abre una terminal y pega esto:

```bash
curl -fsSL https://raw.githubusercontent.com/Imcab/qav250-puente/main/instalar.sh | bash
```

Te pedirá tu contraseña una vez. El instalador:

- instala los paquetes que faltan (git, python3-venv, libusb);
- descarga el puente en `~/qav250-puente`, con sus librerías de Python en un entorno aparte;
- da permisos de USB para el Switch y la Pixhawk, para que no haga falta sudo;
- agrega el comando `qav250-puente` y el acceso **QAV250 Puente** al menú de apps.

Para actualizar, corre el mismo comando otra vez.

## Usar

1. Conecta la Pixhawk a la laptop por USB. **Sin hélices o con el dron amarrado** si solo vas a probar.
2. Abre **QAV250 Puente** desde el menú de apps, o en una terminal escribe:
   ```bash
   qav250-puente --max-acelerador 35
   ```
3. Conecta el Switch a la laptop con un cable USB-C y abre la app QAV250 desde el menú de homebrew.

Para salir, presiona Ctrl+C. Antes de cerrar, el puente desarma el dron.

### Opciones

| Opción | Para qué |
|---|---|
| `--max-acelerador 35` | Tope duro de acelerador en %. El Switch nunca puede pasarlo. Por defecto es 45. |
| `--pixhawk /dev/ttyUSB0` | Conectarse por la radio de telemetría en lugar de por USB. La velocidad queda en 57600. |
| `--baud N` | Cambiar la velocidad del puerto serial. |

Las bitácoras se guardan en `~/qav250-puente/logs/`, y los registros de vuelo que bajes desde la app en `~/qav250-puente/logs/ulog/`.

## Seguridad

Estos cortes viven en el puente y no dependen del Switch:

- Si pasan 0.3 s sin órdenes del Switch (por ejemplo, si se desconecta el cable), el acelerador baja a 0 y el dron se desarma.
- **B** en el Switch fuerza el desarmado de inmediato.
- Solo arma si el acelerador está en 0.
- El acelerador tiene un tope duro, y la prueba de motores tiene un tope de 15 %.

## Si algo no funciona

- **No encuentra la Pixhawk:** desconéctala y vuelve a conectarla. Revisa que aparezca en `ls /dev/serial/by-id/`.
- **No ve el Switch:** usa un cable USB-C de datos (no solo de carga) y abre la app antes o después de arrancar el puente; se reconecta solo.
- **La radio de telemetría no aparece en `/dev/ttyUSB0`:** el paquete `brltty` de Ubuntu a veces la acapara. Quítalo con `sudo apt remove brltty`. Después cierra sesión y vuelve a entrar.
