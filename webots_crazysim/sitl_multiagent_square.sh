#!/bin/bash
# ==============================================================================
# Avvio unificato Webots + CrazySim SITL per N droni in formazione quadrata
# (stessa CLI e stessi nomi modello ufficiali di CrazySim).
#
# Uso:
#   ./sitl_multiagent_square.sh [-n <num_vehicles>] [-m <model_type>]
#
# Esempi:
#   ./sitl_multiagent_square.sh -n 4 -m cf2x_T350   # 4 droni Brushed (default)
#   ./sitl_multiagent_square.sh -n 4 -m cf21B_500   # 4 droni Brushless
#   ./sitl_multiagent_square.sh -n 1 -m cf21B_500   # 1 drone Brushless
#
# Modelli supportati: cf2x_T350 (default), cf2x_L250, cf2x_P250, cf21B_500
# ==============================================================================

set -e

usage() {
    echo "Descrizione: Avvia N droni Crazyflie SITL in formazione quadrata su Webots."
    echo "Uso: $0 [-n <num_vehicles>] [-m <model_type>]"
    echo ""
    echo "Model types: cf2x_T350 (default), cf2x_L250, cf2x_P250, cf21B_500"
}

NUM_VEHICLES=""
MODEL_TYPE=""

while getopts ":n:m:h" option; do
    case "${option}" in
        n) NUM_VEHICLES="${OPTARG}";;
        m) MODEL_TYPE="${OPTARG}";;
        h) usage; exit 0;;
        :)
            echo "Errore: l'opzione -${OPTARG} richiede un argomento." >&2
            usage
            exit 1
            ;;
        \?)
            echo "Errore: opzione non valida -${OPTARG}." >&2
            usage
            exit 1
            ;;
    esac
done

num_vehicles=${NUM_VEHICLES:-4}
model_type=${MODEL_TYPE:-"cf2x_T350"}

if ! [[ "$num_vehicles" =~ ^[0-9]+$ ]] || [ "$num_vehicles" -lt 1 ] || [ "$num_vehicles" -gt 255 ]; then
    echo "Errore: numero di droni non valido '$num_vehicles' (consentito: 1..255)." >&2
    exit 1
fi

case "$model_type" in
    cf2x_T350|cf2x_L250|cf2x_P250|cf21B_500) ;;
    *)
        echo "Errore: modello '$model_type' non supportato." >&2
        echo "Modelli supportati: cf2x_T350 (default), cf2x_L250, cf2x_P250, cf21B_500" >&2
        exit 1
        ;;
esac

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
CTRL_DIR="${SCRIPT_DIR}/controllers/crazysim_webots"
WORLD_FILE="${SCRIPT_DIR}/worlds/arena_sitl_generated.wbt"
CF2_BIN="/home/prisma/CrazySim/crazyflie-firmware/sitl_make/build/cf2"

if [ ! -x "$CF2_BIN" ]; then
    echo "Errore: firmware SITL non trovato in $CF2_BIN"
    echo "Compilalo prima con: cd /home/prisma/CrazySim/crazyflie-firmware/sitl_make/build && cmake .. && make -j\$(nproc) all"
    exit 1
fi

# 1. Compila il controller C++ di Webots
echo "[1/4] Compilazione controller C++ crazysim_webots..."
make -C "$CTRL_DIR"

# 2. Genera dinamicamente il mondo Webots per N droni e modello scelto
echo "[2/4] Generazione mondo Webots ($num_vehicles droni, modello $model_type)..."
python3 - "$num_vehicles" "$model_type" "$WORLD_FILE" << 'EOF'
import math
import sys

n = int(sys.argv[1])
model = sys.argv[2]
out_path = sys.argv[3]

denom = math.ceil(math.sqrt(n))
coords = [(i % denom, i // denom) for i in range(n)]
xs = [c[0] for c in coords]
ys = [c[1] for c in coords]

if model == "cf21B_500":
    proto_file = "../protos/CrazyflieBrushlessSITL.proto"
    proto_name = "CrazyflieBrushlessSITL"
    z0 = 0.016
    extra_fields = ""
else:
    proto_file = "../protos/CrazyflieSITL.proto"
    proto_name = "CrazyflieSITL"
    z0 = 0.015
    mass_map = {"cf2x_T350": 0.0379, "cf2x_L250": 0.0319, "cf2x_P250": 0.0318}
    extra_fields = f"  bodyMass {mass_map[model]}\n"

cx = max(xs) / 2.0
cy = max(ys) / 2.0
floor_size = max(4.0, float(denom + 3))

if n == 1:
    cam_pos = (0.0, -1.6, 1.1)
else:
    span = max(max(xs), max(ys))
    cam_pos = (cx, cy - (2.0 + 1.0 * span), 1.3 + 0.6 * span)

lines = [
    "#VRML_SIM R2025a utf8",
    "",
    'EXTERNPROTO "https://raw.githubusercontent.com/cyberbotics/webots/R2025a/projects/objects/floors/protos/RectangleArena.proto"',
    f'EXTERNPROTO "{proto_file}"',
    "",
    "WorldInfo {",
    "  info [",
    f'    "PRISMA Lab - Webots CrazySim SITL ({n} droni, modello {model})"',
    '    "Generato automaticamente da sitl_multiagent_square.sh"',
    "  ]",
    f'  title "PRISMA Arena - Webots SITL ({n} droni, {model})"',
    "  basicTimeStep 4",
    "  FPS 60",
    "  optimalThreadCount 4",
    '  coordinateSystem "ENU"',
    "}",
    "",
    "Viewpoint {",
    "  orientation -0.32 0.35 0.88 1.85",
    f"  position {cam_pos[0]} {cam_pos[1]} {cam_pos[2]}",
    "}",
    "",
    "Background {",
    "  skyColor [",
    "    0.18 0.20 0.24",
    "  ]",
    "}",
    "",
    "DirectionalLight {",
    "  ambientIntensity 0.6",
    "  direction 0.2 0.4 -1",
    "  intensity 1.2",
    "}",
    "",
    "PointLight {",
    "  attenuation 0 0 1",
    "  intensity 1.5",
    f"  location {cx} {cy} 3",
    "}",
    "",
    "RectangleArena {",
    f"  translation {cx} {cy} 0",
    f"  floorSize {floor_size} {floor_size}",
    "  floorTileSize 0.5 0.5",
    "  wallHeight 0.15",
    "}",
    "",
]

for i, (x, y) in enumerate(coords):
    lines.extend([
        f"{proto_name} {{",
        f"  translation {x} {y} {z0}",
        f'  name "cf_{i + 1:02d}"',
        '  controller "crazysim_webots"',
        "  controllerArgs [",
        f'    "{i}"',
        f'    "{model}"',
        "  ]",
        *( [extra_fields.rstrip("\n")] if extra_fields else [] ),
        "}",
        "",
    ])

with open(out_path, "w", encoding="utf-8") as f:
    f.write("\n".join(lines))
EOF

# Pulizia automatica delle istanze firmware cf2 quando Webots viene chiuso
cleanup() {
    echo "Chiusura istanze firmware SITL cf2..."
    pkill -x cf2 2>/dev/null || true
}
trap cleanup EXIT INT TERM

# Chiude eventuali vecchie istanze cf2
pkill -x cf2 2>/dev/null || true

# Attende che Webots abbia effettivamente fatto bind sulla porta UDP prima di avviare cf2
wait_udp_port() {
    local hex_port
    hex_port=$(printf '%04X' "$1")
    for _ in $(seq 1 100); do
        if grep -qi ":${hex_port} " /proc/net/udp 2>/dev/null; then
            sleep 0.2
            return 0
        fi
        sleep 0.2
    done
}

# 3. Avvia gli N firmware SITL cf2 in directory isolate (come sitl_multiagent_square.sh di CrazySim)
echo "[3/4] Preparazione $num_vehicles firmware SITL cf2 su porte 19950..$((19950 + num_vehicles - 1))..."
for ((i = 0; i < num_vehicles; i++)); do
    port=$((19950 + i))
    work_dir="/tmp/cf2_webots_${i}"
    mkdir -p "$work_dir"
    (
        wait_udp_port "$port"
        cd "$work_dir"
        exec stdbuf -oL "$CF2_BIN" "$port" > "/tmp/cf2_webots_${i}.log" 2>&1
    ) &
done

# 4. Avvia Webots in primo piano
echo "[4/4] Avvio Webots su $WORLD_FILE ..."
webots "$WORLD_FILE"
