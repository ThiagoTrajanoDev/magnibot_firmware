# MagniBot

Projeto final da disciplina de Sistemas Embarcados (2026.2): firmware de um braço robótico MagniBot de 5/6 graus de liberdade, controlado por um ESP32-S3 DevKitC-1. O firmware é escrito em C, com ESP-IDF e FreeRTOS, em arquitetura modular, com telemetria e controle por UART/USB Serial, interfaces para servos, sensores, botões e LED RGB e parada de emergência com latch.

## Estrutura

- `firmware/`: código-fonte do firmware, testes, scripts e configuração de build (ESP-IDF).
- `doc/`: documentação e material de acompanhamento do projeto.

## Executar com o gêmeo digital (Linux)

Requisitos: Python 3.10 ou superior, ambiente gráfico, ESP-IDF 6.1 instalado com
as ferramentas para ESP32-S3 e acesso à porta serial USB. O script ativa uma
instalação existente do ESP-IDF; ele não instala a toolchain.

Na raiz do repositório, prepare as dependências uma vez:

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r magnibot_gemeo_digital/requirements.txt
```

Antes de gravar, apoie o braço, desligue a alimentação dos servos e feche outros
monitores seriais. O reset após a gravação inicia automaticamente a pose IDLE.

```bash
python magnibot_gemeo_digital/gemeo.py --porta /dev/ttyACM0 --flash
```

Esse comando ativa o ESP-IDF, compila o perfil `bench`, grava o ESP e abre a
interface. Uma falha no build ou na gravação interrompe o fluxo. Troque a porta
se necessário. Não é preciso executar `source` do ESP-IDF manualmente.

Se houver várias instalações, informe o script de ativação desejado:

```bash
python magnibot_gemeo_digital/gemeo.py --porta /dev/ttyACM0 --flash \
  --idf-activate /caminho/para/activate_idf.sh
```

Nas próximas sessões, ative novamente `.venv` e escolha:

```bash
# Abrir a interface sem compilar ou gravar:
python magnibot_gemeo_digital/gemeo.py --porta /dev/ttyACM0

# Compilar e abrir sem gravar:
python magnibot_gemeo_digital/gemeo.py --porta /dev/ttyACM0 --build

# Visualização com dados simulados, sem hardware:
python magnibot_gemeo_digital/gemeo.py --simular
```

**Start** inicia a varredura; **DESLOCAMENTO** envia a confirmação para buscar o
alvo salvo, quando o firmware permite; **Emergência** solicita a parada com latch.
Os comandos de ângulo na caixa de texto alteram somente o desenho, não os servos.
A interface recebe referências comandadas, não posições físicas medidas. A base
é uma estimativa visual limitada a ±45°. Simulação não equivale a teste físico.

O caminho do diagnóstico serial é mostrado no terminal. Por padrão, as capturas
ficam em `$XDG_STATE_HOME/magnibot/` ou, quando essa variável não está definida,
em `~/.local/state/magnibot/`, organizadas por data.
Use `--log /caminho/diagnostico.jsonl` para escolher outro arquivo.

## Equipe

- Lucas Nogueira Aiello
- Luiza Bruna Apolinario Ribeiro
- Marino Paulino Mouzinho da Silva
- Mayara do Nascimento Silva
- Thiago Trajano Farias
