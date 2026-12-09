# Project Car — Mapeamento 3D, Telemetria e Controle Embarcado

Projeto completo de carrinho robótico com ESP32-CAM, controle embarcado (pan-tilt e tração) e pipeline em Python para captura de vídeo, calibração de câmera ChArUco e reconstrução 3D (SfM/MVS com COLMAP).

## Fluxo de Funcionamento

1. **Firmware embarcado (`firmware/esp32cam/`, `firmware/control/`)**: transmite vídeo ao vivo via HTTP/MJPEG a partir da ESP32-CAM e recebe comandos de controle de direção e pan-tilt.
2. **Captura de sessões (`mapping capture`)**: consome stream ao vivo (HTTP/MJPEG ou RTSP) ou vídeo gravado (`.mp4`), salvando quadros JPEG e o manifesto `session.json` em `sessions/<nome>/`.
3. **Calibração da câmera (`mapping calibrate`)**: processa quadros de um tabuleiro ChArUco (`board.json`) para estimar os parâmetros intrínsecos e coeficientes de distorção (`calibration.json`).
4. **Reconstrução 3D e escala métrica (`src/mapping/`, `scripts/`)**: executa reconstrução esparsa/densa com COLMAP (CUDA), aplica escala métrica e exporta a nuvem de pontos (`.ply`).

## Tecnologias Empregadas

- **Pipeline de Visão e Mapeamento**: Python 3.12+, OpenCV (`opencv-python`), PyAV (`av`), NumPy, Pillow, `plyfile`, COLMAP (CUDA)
- **Firmware Embarcado**: C++ / Arduino / PlatformIO (ESP32 e ESP32-CAM)
- **Testes e Empacotamento**: `setuptools`, `pytest`

## Instalação, Configuração e Execução

### 1. Criar ambiente virtual e instalar o pacote Python

```powershell
python -m venv .venv
.\.venv\Scripts\python -m pip install -e ".[test]"
```

### 2. Capturar uma sessão de vídeo

```powershell
# A partir de stream ao vivo (pressione Enter para salvar quadro, 'q' para encerrar)
.\.venv\Scripts\mapping capture http://camera.local:81/stream --session sessions/sala

# A partir de arquivo de vídeo
.\.venv\Scripts\mapping capture sala.mp4 --session sessions/replay --interval-s 1
```

### 3. Calibrar a câmera com tabuleiro ChArUco

Crie um arquivo `board.json` com as dimensões medidas do tabuleiro impresso:

```json
{"dictionary":"DICT_4X4_50","squares_x":7,"squares_y":5,"square_m":0.03,"marker_m":0.022}
```

Execute a calibração:

```powershell
.\.venv\Scripts\mapping calibrate --session sessions/tabuleiro --board board.json --output calibration.json
```

### 4. Firmware e testes

- **Firmware**: configure as credenciais de Wi-Fi a partir dos exemplos em `firmware/` (não versionar `wifi_config.h`) e compile com Arduino CLI ou PlatformIO.
- **Testes**:

```powershell
.\.venv\Scripts\python -m pytest
```
