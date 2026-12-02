#!/usr/bin/env bash
# Instalador del puente Switch <-> Pixhawk del QAV250 (Ubuntu 22.04 / 24.04).
#
#   curl -fsSL https://raw.githubusercontent.com/Imcab/qav250-puente/main/instalar.sh | bash
#
# Se puede correr otra vez para actualizar.
set -euo pipefail

REPO="${QAV250_REPO:-https://github.com/Imcab/qav250-puente.git}"
DIR="${QAV250_DIR:-$HOME/qav250-puente}"
BIN="$HOME/.local/bin"

verde() { printf '\033[1;32m%s\033[0m\n' "$*"; }
paso()  { printf '\n\033[1;36m==> %s\033[0m\n' "$*"; }
error() { printf '\033[1;31mError: %s\033[0m\n' "$*" >&2; exit 1; }

[ "$(uname -s)" = Linux ] || error "este instalador es para Ubuntu (Linux)."
command -v apt-get >/dev/null || error "no encontré apt-get; este instalador es para Ubuntu."

if [ "$(id -u)" -eq 0 ]; then
  SUDO=""
  [ -n "${SUDO_USER:-}" ] && error "córrelo sin sudo; te pedirá la contraseña cuando la necesite."
else
  command -v sudo >/dev/null || error "falta sudo."
  SUDO="sudo"
  echo "Te voy a pedir tu contraseña para instalar paquetes y los permisos de USB."
  # con "curl | bash" la entrada es el pipe; la contraseña se lee de la terminal
  if (: </dev/tty) 2>/dev/null; then sudo -v </dev/tty; else sudo -v; fi
fi

paso "1/5  Paquetes del sistema"
$SUDO apt-get update -qq
$SUDO env DEBIAN_FRONTEND=noninteractive apt-get install -y -qq \
  git python3 python3-venv python3-pip libusb-1.0-0 >/dev/null
verde "listo"

paso "2/5  Descargando el puente en $DIR"
if [ -d "$DIR/.git" ]; then
  git -C "$DIR" pull --ff-only -q
else
  [ -e "$DIR" ] && error "$DIR ya existe y no es una copia de este repo; muévelo o bórralo."
  git clone -q "$REPO" "$DIR"
fi
verde "listo"

paso "3/5  Librerías de Python (en un entorno aparte, no toca tu sistema)"
python3 -m venv "$DIR/.venv"
"$DIR/.venv/bin/pip" install -q --upgrade pip
"$DIR/.venv/bin/pip" install -q -r "$DIR/requirements.txt"
verde "listo"

paso "4/5  Permisos de USB (Switch y Pixhawk sin sudo)"
$SUDO install -D -m 644 "$DIR/51-qav250.rules" /etc/udev/rules.d/51-qav250.rules
$SUDO udevadm control --reload-rules 2>/dev/null || true
$SUDO udevadm trigger --subsystem-match=usb --subsystem-match=tty 2>/dev/null || true
# dialout: para la radio de telemetría (/dev/ttyUSB*)
if [ "$(id -u)" -ne 0 ] && ! id -nG "$USER" | grep -qw dialout; then
  $SUDO usermod -aG dialout "$USER"
  RELOGIN=1
fi
verde "listo"

paso "5/5  Comando qav250-puente y acceso en el menú de apps"
mkdir -p "$BIN" "$HOME/.local/share/applications"
cat > "$BIN/qav250-puente" <<EOF
#!/usr/bin/env bash
cd "$DIR" && exec "$DIR/.venv/bin/python" "$DIR/puente_switch.py" "\$@"
EOF
chmod +x "$BIN/qav250-puente"
cat > "$HOME/.local/share/applications/qav250-puente.desktop" <<EOF
[Desktop Entry]
Type=Application
Name=QAV250 Puente
Comment=Puente entre la app del Switch y la Pixhawk
Exec=bash -c '"$BIN/qav250-puente" --max-acelerador 35; echo; read -rp "Enter para cerrar"'
Icon=input-gaming
Terminal=true
Categories=Utility;
EOF
"$DIR/.venv/bin/python" -c "import pymavlink, usb.core, rich, pyulog, numpy" \
  || error "las librerías no quedaron bien instaladas."
verde "listo"

echo
verde "Puente instalado."
echo "  Abrir: busca \"QAV250 Puente\" en tus apps, o en una terminal escribe:"
echo "         qav250-puente --max-acelerador 35"
echo "  Bitácoras y registros de vuelo: $DIR/logs"
case ":$PATH:" in *":$BIN:"*) ;; *) echo "  (Si la terminal no encuentra qav250-puente, abre una nueva o usa $BIN/qav250-puente)";; esac
[ "${RELOGIN:-0}" = 1 ] && echo "  Para usar la radio de telemetría, cierra sesión y vuelve a entrar una vez."
exit 0
