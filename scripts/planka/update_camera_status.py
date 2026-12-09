"""Atualiza no Planka os cartoes da camera ESP32-CAM.

A API do Planka exige autenticacao. As credenciais ficam no ambiente:

    PLANKA_AGENT_USERNAME  usuario do Planka
    PLANKA_AGENT_PASSWORD  senha do Planka

O script nao grava credenciais no repositorio e apaga o token no final.

Uso:

    $env:PLANKA_AGENT_USERNAME = 'usuario'
    $env:PLANKA_AGENT_PASSWORD = 'senha'
    python scripts/planka/update_camera_status.py

O que ele faz:

* move "V01 - Video basico ESP32-CAM 320x240" de "Concluido" para "Validar",
  porque o ensaio de 21/11/2026 nao se sustenta mais: a camera e inicializada
  mas nao entrega quadro e o /capture responde HTTP 503;
* acrescenta a esse cartao os itens de checklist do diagnostico de 26/11/2026;
* acrescenta um item ao cartao "E01-T01" apontando o diagnostico.
"""

import json
import os
import sys
import urllib.error
import urllib.request

BASE = os.environ.get('PLANKA_API', 'http://192.168.10.1:3000/api')
BOARD_NAME = 'Carrinho 2WD · Controle, vídeo e mapeamento 3D'
VIDEO_CARD = 'V01 · Vídeo básico ESP32-CAM 320×240'
TASK_CARD = 'E01-T01 · Captura no computador: código e ensaio real registrados'
LISTS = ['Referências e decisões', 'A fazer', 'Em andamento', 'Validar', 'Concluído', 'Futuro']
TOKEN = None


def api(method, path, body=None):
    headers = {'Content-Type': 'application/json'}
    if TOKEN:
        headers['Authorization'] = 'Bearer ' + TOKEN
    request = urllib.request.Request(
        BASE + path, method=method, headers=headers,
        data=json.dumps(body).encode() if body is not None else None)
    try:
        with urllib.request.urlopen(request, timeout=20) as response:
            return json.load(response)
    except urllib.error.HTTPError as error:
        raise RuntimeError(f'{method} {path}: HTTP {error.code} {error.read().decode()[:300]}') from None


NEW_TASKS = [
    'Diagnosticar por que VSYNC/HREF/PCLK do OV2640 não alternam (docs/epico-01/E01-T01-diagnostico-camera.md)',
    'Medir o fio VSYNC no módulo e no conector da ESP32-CAM para separar módulo de flat',
    'Ensaio cruzado com outro módulo OV2640 ou outra ESP32-CAM',
    'Corrigir o /status do firmware de vídeo: ready precisa refletir quadro, não só esp_camera_init',
]

VIDEO_DESCRIPTION = (
    'Escopo implementado e validado em 21/11/2026: firmware mínimo AI-Thinker/OV2640; '
    '/status e /capture na porta 80, /stream MJPEG na 81; JPEG, stream, reinício e preservação '
    'de quadros após interrupção. Um consumidor contínuo por vez.\n\n'
    'Revalidado em 26/11/2026 e devolvido para Validar: a câmera continua identificando e '
    'configurando o OV2640 (PID 0x26, VER 0x42), mas não entrega quadro — VSYNC/HREF/PCLK não '
    'alternam e /capture responde HTTP 503. O diagnóstico isolado está em '
    'docs/epico-01/E01-T01-diagnostico-camera.md; a causa final (módulo da câmera ou flat) '
    'depende da medição física listada nos itens do checklist.\n\n'
    'Não inclui ponte UART, antena externa validada, retransmissão pelo Raspberry nem '
    'estabilidade integrada no carrinho. Referência: firmware/esp32cam/README.md e '
    'docs/epico-01/E01-T01-captura-video.md.'
)


def main():
    global TOKEN
    user = os.environ.get('PLANKA_AGENT_USERNAME')
    password = os.environ.get('PLANKA_AGENT_PASSWORD')
    if not user or not password:
        raise SystemExit('Defina PLANKA_AGENT_USERNAME e PLANKA_AGENT_PASSWORD no ambiente.')
    TOKEN = api('POST', '/access-tokens', {'emailOrUsername': user, 'password': password})['item']
    try:
        projects = api('GET', '/projects')
        project = next(x for x in projects['items'] if x['name'] == 'second life')
        boards = projects.get('included', {}).get('boards', [])
        board = next(x for x in boards if x['projectId'] == project['id'] and x['name'] == BOARD_NAME)
        board_id = board['id']

        snapshot = api('GET', f'/boards/{board_id}')
        included = snapshot.get('included', {})
        lists = {x['name']: x for x in included.get('lists', [])}
        cards = {x['name']: x for x in included.get('cards', [])}
        existing_tasks = {(x['cardId'], x['name']) for x in included.get('tasks', [])}

        video = cards[VIDEO_CARD]
        validate = lists['Validar']
        done = lists['Concluído']
        if video['listId'] != validate['id']:
            api('PATCH', f'/cards/{video["id"]}', {'listId': validate['id'], 'position': 999999})
        if (video.get('description') or '') != VIDEO_DESCRIPTION:
            api('PATCH', f'/cards/{video["id"]}', {'description': VIDEO_DESCRIPTION})
        position = max((x['position'] for x in included.get('cards', [])
                        if x['listId'] == validate['id']), default=0) + 65536
        for index, name in enumerate(NEW_TASKS, 1):
            if (video['id'], name) not in existing_tasks:
                api('POST', f'/cards/{video["id"]}/tasks',
                    {'name': name, 'position': position + index * 65536})

        task_card = cards[TASK_CARD]
        note = ('Ensaio de 21/11/2026 registrado. Em 26/11/2026 o diagnostico isolado mostrou que a '
                'ESP32-CAM identifica e configura o OV2640 mas não entrega quadro: VSYNC/HREF/PCLK '
                'não alternam e /capture responde HTTP 503. Ver '
                'docs/epico-01/E01-T01-diagnostico-camera.md.')
        if note not in (task_card.get('description') or ''):
            api('PATCH', f'/cards/{task_card["id"]}',
                {'description': (task_card.get('description') or '') + '\n\n' + note})

        verified = api('GET', f'/boards/{board_id}')
        result = verified.get('included', {})
        video_after = next(x for x in result.get('cards', []) if x['id'] == video['id'])
        tasks_after = [x['name'] for x in result.get('tasks', []) if x['cardId'] == video['id']]
        print(json.dumps({
            'board_id': board_id,
            'board_url': f'http://192.168.10.1:3000/boards/{board_id}',
            'card': VIDEO_CARD,
            'list_before': done['name'],
            'list_after': next(x['name'] for x in result.get('lists', []) if x['id'] == video_after['listId']),
            'tasks_added': [x for x in NEW_TASKS if x in tasks_after],
        }, ensure_ascii=False))
    finally:
        api('DELETE', '/access-tokens/me')


if __name__ == '__main__':
    try:
        main()
    except RuntimeError as error:
        print(str(error), file=sys.stderr)
        raise SystemExit(1)
