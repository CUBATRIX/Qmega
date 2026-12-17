# 🤖 Qmega — Robô de Sumô Autônomo (500g)

> Segunda geração de robô de sumô autônomo, evoluído a partir das lições aprendidas com o protótipo Atom.

![Status](https://img.shields.io/badge/Status-Em%20Evolu%C3%A7%C3%A3o-brightgreen) ![Categoria](https://img.shields.io/badge/Categoria-Mini%20Sum%C3%B4%20\(500g\)-blue) ![Microcontrolador](https://img.shields.io/badge/MCU-ESP32-E7352C)

---

## 📋 Visão Geral

O **Qmega** (480 g) representa um salto de arquitetura em relação ao Atom. Ele abandona a leitura analógica dos sensores IR Sharp em favor de sensores digitais a laser via **I2C**, adota um **ESP32** para maior poder de processamento e incorpora um **giroscópio (MPU)** e uma **tela OLED** para diagnóstico em tempo real sem necessidade de computador.

---

## ⚙️ Especificações Técnicas (Hardware)

| Componente | Especificação |
| :--- | :--- |
| **Peso** | 480 g *(com chumbinho de pneu; \~410 g sem lastro)* |
| **Microcontrolador** | ESP32 |
| **Sensores de Oponente** | GY-VL53L0X (Laser / ToF - I2C) |
| **Unidade Inercial** | MPU / Giroscópio (auxílio na perseguição) |
| **Display** | Tela OLED (leitura de estados em tempo real) |
| **Motores** | 1 par de motores (336 RPM, 6 V) |
| **Driver de Motor** | DRV8833 *(máx. 10 V)* |
| **Alimentação** | Bateria LiPo 2S (7,4 V, 850 mAh) |
| **Chassi** | Assoalho 100% em metal, sensores próximos à base com entradas em cone |

### 🔄 Principais Evoluções (Atom → Qmega)

* **Sensores e MCU:** A troca para sensores I2C eliminou o ruído natural das entradas analógicas do ESP32 (problema que havia feito o ESP32 ser descartado no primeiro projeto).
* **Simplificação Mecânica:** Remoção do segundo par de motores e redução de 500 RPM para 336 RPM para maior controle e torque.
* **Depuração Rápida:** Adição de tela OLED para checagem de estados diretamente na arena.

---

## 🧠 Estratégia de Combate

A lógica de combate do Qmega é direta e reativa:

1. **Procurar** o oponente na arena.
2. **Perseguir** utilizando o giroscópio/MPU para manter o alinhamento.
3. **Caçar** e empurrar o adversário para fora do dohyo.

---

## 🖼️ Chassi e Modelagem CAD

*(Substitua os caminhos abaixo pelos links/arquivos das imagens salvas no seu repositório)*

| Vista em Perspectiva | Vista Lateral |
| :---: | :---: |
| ![Vista em Perspectiva Qmega](docs/images/qmega_perspectiva.png) | ![Vista Lateral Qmega](docs/images/qmega_lateral.png) |

---

## 📊 Avaliação de Desempenho

De modo geral, o Qmega apresentou um **desempenho dentro do esperado**.

### Pontos de Atenção Observados:

* **Autonomia em lutas acirradas:** Embora a bateria 2S tenha trazido confiabilidade energética, notou-se no TRIF que ela descarrega muito mais rápido que competidores que utilizam sistemas 3S.
* **Adversidades de competição:** Falta de preparo no código/hardware para lidar com iscas e bandeiras comuns em torneios mais profissionais.
* **Sobretensão nos motores:** É necessário monitorar o desgaste dos motores, pois são nominais de 6 V operando com 7,4 V.
* **Geometria e Lâmina:** Para parâmetros competitivos, o chassi ainda é considerado alto demais e carece de uma lâmina frontal apropriada para rampar o oponente.
* **Distribuição de peso:** O assoalho de metal pode ser fino demais, influenciando no equilíbrio e obrigando o uso de chumbinho de pneu para atingir o limite de peso.

---

## 🚀 Próximos Passos e Melhorias (Roadmap)

* \[ \] **Upgrade de Energia (3S):** Avaliar a migração para bateria 3S. *(Nota técnica: baterias 3S operam em \~11,1 V nominais, o que exigirá a substituição dos motores de 6 V e do driver DRV8833, que suporta no máximo 10 V).*
* \[ \] **Mais Sensores:** Adicionar mais 2 sensores para melhorar a leitura lateral e lidar com estratégias adversárias (como bandeiras).
* \[ \] **Refinamento de Controle:** Melhorar o algoritmo **PID** de perseguição ao oponente.
* \[ \] **Novo Chassi:** Reduzir a altura do centro de gravidade e projetar uma lâmina eficiente.

---

## 👥 Autores e Créditos

* **Arthur Hirury Hwang Bo** — Modelagem 3D, Mecânica e Eletrônica