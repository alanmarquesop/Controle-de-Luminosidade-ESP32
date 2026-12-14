# Sistema de Controle de Luminosidade em Malha Fechada (ESP32 + WebSockets)

Sistema embarcado de controle automático de iluminação desenvolvido em **C++ (ESP32)** com telemetria bidirecional em tempo real via **WebSockets (WSS/JSON)** e supervisão remota. O projeto integra modelagem matemática de sistemas dinâmicos, filtragem digital de sinais e comparação experimental entre três estratégias de controle: **PI Clássico**, **Espaço de Estados** e **Lógica Fuzzy**.

> Projeto desenvolvido no Departamento de Engenharia de Controle e Automação da **Universidade Federal de Ouro Preto (UFOP)**.

---

## Problema e Objetivo

Sistemas de iluminação em malha aberta desperdiçam energia e não compensam variações de luz ambiente. Além disso, sensores ópticos de baixo custo (como o LDR) sofrem com ruídos elétricos e oscilações da rede elétrica (60 Hz). 

O objetivo deste projeto foi construir uma bancada física e um firmware capaz de:
1. **Filtrar ruídos de medição** em tempo real sem atrasar a dinâmica da planta.
2. **Estabilizar a iluminância (Lux)** diante de perturbações externas utilizando diferentes técnicas de controle.
3. **Permitir supervisão e sintonia remota** (ajuste de *setpoint*, troca de controladores e alteração de ganhos em tempo real) sem necessidade de regravar o microcontrolador.

---
