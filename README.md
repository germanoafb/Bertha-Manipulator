# BERTHA — Manipulador Robótico Autônomo

Braço robótico estilo MeArm (MDF), com **3 articulações acionadas** (base, ombro e cotovelo) e uma **garra**, controlado por Arduino Uno. Ele pega um objeto na posição **ORIGEM** e o solta na posição **DESTINO** de forma autônoma, depois de um único comando de início.

Código: [`bertha/bertha.ino`](bertha/bertha.ino)

**Disciplina:** Robótica — Atividade Integradora, oferta 2026/2

### Integrantes

| Nome | RA |
|---|---|
| Alvaro Caixeta de Souza Neto | 5156254 |
| Gabriel de Morais | 5159144 |
| Germano Augusto Freitas Barbosa | 5156810 |
| Julia Mendes Tristão Silva | 5158784 |
| Kevin Ferreira Rosa | 5145767 |
| Otavio Manoel Matos | 5159430 |

---

## 1. Como o código atende ao roteiro

| Requisito do roteiro | Onde está no código |
|---|---|
| 3 articulações programáveis + garra | Base (pino 9), ombro (10), cotovelo (11), garra (6). Seção 4 do código e modelo cinemático abaixo |
| Agarrar, deslocar e soltar um objeto entre posições definidas | Programa de 10 etapas (`carregarPadrao`): ORIGEM → DESTINO |
| Comando de início e ciclo autônomo | Botão no pino 2 **ou** `S` no Serial → `executarCiclo()` roda as 10 etapas sem intervenção |
| Início e fim do ciclo definidos | Início: braço em HOME + gatilho. Fim: objeto solto no DESTINO, braço de volta em HOME e mensagem `FIM DO CICLO` |
| Demonstração repetida | Comando `VAIVEM n`: faz n ciclos alternando ida e volta, então o objeto retorna sozinho |
| Precisão/repetibilidade | Log CSV de cada etapa (`LOG;...`) com ângulos e posição (x, y, z) calculada pela cinemática |
| Segurança | Parada de emergência (pino 3, `X` ou qualquer tecla durante o ciclo), limites de ângulo por servo, limite de velocidade, partida sem tranco e garra que não abre sozinha ao rearmar |
| Matrizes de transformação do robô construído | Comando `MATRIZES` imprime A1…A4 e T04 da pose atual, calculadas pelo próprio Arduino |
| Teach-in (desejável) | `J`, `M`, `TESTAR`, `GRAVAR`, `SALVAR` (EEPROM) |
| Cinemática inversa (extra) | `XYZ x y z` calcula os ângulos e `IR` executa |

---

## 2. Ligações elétricas

| Item | Ligação |
|---|---|
| Servo base | sinal → D9 |
| Servo esquerdo (ombro) | sinal → D10 |
| Servo direito (cotovelo) | sinal → D11 |
| Servo garra | sinal → D6 |
| Botão INICIAR | D2 ↔ GND (sem botão: encostar um jumper de D2 no GND) |
| Botão EMERGÊNCIA | D3 ↔ GND (opcional; usa o pull-up interno) |
| LED de estado | LED da placa (D13) |
| VCC dos servos | +5 V da fonte externa de 5 V / 5 A (pela protoboard) |
| GND | **GND da fonte ligado ao GND do Arduino** (obrigatório) |
| Arduino | USB do PC (alimentação + Serial 115200) |

Os servos **não** são alimentados pelo 5 V do Arduino, porque quatro servos puxam mais corrente do que a USB fornece. Recomendação: um capacitor de 470–1000 µF entre +5 V e GND na protoboard, perto dos servos.

LED: piscando devagar = OCIOSO; aceso = EXECUTANDO; piscando rápido = EMERGÊNCIA.

---

## 3. Software: diagrama de estados

```mermaid
stateDiagram-v2
    [*] --> OCIOSO: setup() (vai para HOME sem tranco)
    OCIOSO --> EXECUTANDO: botão D2 ou "S" / "VAIVEM n"
    EXECUTANDO --> OCIOSO: 10 etapas concluídas (FIM DO CICLO)
    EXECUTANDO --> EMERGENCIA: botão D3, "X" ou qualquer tecla
    OCIOSO --> EMERGENCIA: botão D3 ou "X"
    EMERGENCIA --> OCIOSO: "R" (volta a HOME devagar)
```

### Etapas do ciclo autônomo

| # | Etapa | Base | Ombro | Cotovelo | Garra |
|---|---|---|---|---|---|
| 0 | HOME_INICIO | 75 (frente) | 90 | 90 | aberta |
| 1 | IR_ORIGEM | 5 (esquerda) | 88 | 98 | aberta |
| 2 | DESCER_ORIGEM | 5 | 112 | 122 | aberta |
| 3 | FECHAR_GARRA | 5 | 112 | 122 | **fechada** |
| 4 | LEVANTAR | 5 | 70 | 80 | fechada |
| 5 | TRANSPORTAR | 145 (direita) | 70 | 80 | fechada |
| 6 | DESCER_DESTINO | 145 | 112 | 122 | fechada |
| 7 | ABRIR_GARRA | 145 | 112 | 122 | **aberta** |
| 8 | AFASTAR | 145 | 70 | 80 | aberta |
| 9 | HOME_FIM | 75 | 90 | 90 | aberta |

Todas as juntas se movem **sincronizadas** (chegam juntas) com perfil polinomial de 5ª ordem (`smoothstep5`), que tem velocidade e aceleração nulas no início e no fim de cada movimento. A cada ~10 ms o código verifica a emergência.

---

## 4. Modelo cinemático

### Hipóteses
1. A base gira em torno do eixo vertical (θ1).
2. O servo esquerdo comanda a **haste principal** (ombro, θ2).
3. O servo direito comanda o **antebraço** pelas hastes de transmissão. Como o mecanismo é um paralelogramo, o servo direito define a inclinação **absoluta** do antebraço (φ3), e o ângulo relativo é θ3 = φ3 − θ2.
4. O segundo paralelogramo (peça triangular + haste de 8,5 cm até a parede) mantém a garra **sempre horizontal**. Isso aparece como uma junta passiva θ4 = −(θ2 + θ3).
5. A garra não conta como grau de liberdade do braço.

### Referenciais
- {0}: na mesa, sob o eixo da base. x0 aponta para a frente (base = 75°), z0 aponta para cima, y0 para a esquerda.
- {1}: no eixo do ombro. {2}: no cotovelo. {3}: no punho. {4}: na ponta da garra.

### Parâmetros de Denavit–Hartenberg

| Elo | θ | d (cm) | a (cm) | α |
|---|---|---|---|---|
| 1 | θ1 | D1 = 10,0 | 0 | +90° |
| 2 | θ2 | 0 | L2 = 8,5 | 0 |
| 3 | θ3 | 0 | L3 = 8,5 | 0 |
| 4 | θ4 = −(θ2+θ3) (passiva) | 0 | L4 = 4,0 | 0 |

L4 = 21 − 8,5 − 8,5 ≈ 4 cm, a partir do alcance máximo observado de 21 cm.

### Matriz de cada elo

$$
A_i=\begin{bmatrix}
\cos\theta_i & -\sin\theta_i\cos\alpha_i & \sin\theta_i\sin\alpha_i & a_i\cos\theta_i\\
\sin\theta_i & \cos\theta_i\cos\alpha_i & -\cos\theta_i\sin\alpha_i & a_i\sin\theta_i\\
0 & \sin\alpha_i & \cos\alpha_i & d_i\\
0&0&0&1\end{bmatrix}
$$

Composição da base ao efetuador:

$$T_0^4 = A_1\,A_2\,A_3\,A_4$$

Fazendo as contas, a posição da ponta da garra fica:

$$r = L_2\cos\theta_2 + L_3\cos(\theta_2+\theta_3) + L_4$$
$$x = r\cos\theta_1,\qquad y = r\sin\theta_1,\qquad z = D_1 + L_2\sin\theta_2 + L_3\sin(\theta_2+\theta_3)$$

### Relação servo → junta (no código)

| Junta | Fórmula |
|---|---|
| θ1 | −(servoBase − 75) |
| θ2 | 90 − (servoEsq − 90) → 90° = haste principal vertical |
| φ3 | 0 − (servoDir − 90) → 90° = antebraço horizontal (**hipótese**) |
| θ3 | φ3 − θ2 |

### Cinemática inversa (solução "cotovelo para cima")

$$\theta_1=\operatorname{atan2}(y,x),\quad r'=\sqrt{x^2+y^2}-L_4,\quad h=z-D_1$$
$$\cos\theta_3=\frac{r'^2+h^2-L_2^2-L_3^2}{2L_2L_3},\quad \theta_3=-\arccos(\cdot)$$
$$\theta_2=\operatorname{atan2}(h,r')-\operatorname{atan2}(L_3\sin\theta_3,\;L_2+L_3\cos\theta_3)$$

O código foi testado no computador: para 1 452 combinações de ângulos, a inversa recuperou exatamente os ângulos da direta.

### ⚠️ Calibração pendente

Com os valores atuais, o modelo calcula a garra a **z = 13,4 cm** na pose de pegar (ombro 112, cotovelo 122), mas na prática ela chega perto da mesa. Também prevê 19,5 cm de altura máxima, contra os 14 cm observados. Isso indica que três valores do modelo ainda não batem com o robô:

- `D1`: altura real do **eixo** do ombro (centro do parafuso) em relação à mesa;
- `PHI3_REF`: inclinação real do antebraço quando o servo direito está em 90°;
- `TH2_REF`: inclinação real da haste principal quando o servo esquerdo está em 90°.

**Procedimento:** use `M` para levar o braço às poses INICIAL (90/90), AVANCO (112/122) e ALTO (70/80). Em cada uma, meça com régua a altura da ponta da garra até a mesa e a distância horizontal até o eixo da base. Meça também os ângulos das hastes com um transferidor. Ajuste as constantes até que o comando `STATUS` mostre valores próximos aos medidos. Registre a tabela "calculado × medido" no relatório: ela serve de evidência de validação do modelo.

---

## 5. Comandos (Monitor Serial, 115200 baud, "Nova linha")

| Comando | Função |
|---|---|
| `S` | inicia 1 ciclo ORIGEM → DESTINO |
| `VAIVEM n` | n ciclos alternando ida e volta |
| `X` | parada de emergência (durante o ciclo, qualquer tecla também para) |
| `R` | rearma e volta a HOME devagar, sem abrir a garra |
| `H` | vai para HOME |
| `STATUS` | estado, ângulos, posição (x, y, z) e contagem de ciclos |
| `MATRIZES` | imprime A1, A2, A3, A4 e T04 da pose atual |
| `J B\|E\|D\|G graus` | move uma junta (teach-in), ex.: `J E -3` |
| `M b e d g` | move as 4 juntas para ângulos absolutos |
| `ETAPAS` | lista o programa |
| `TESTAR n` / `GRAVAR n` | vai para a pose da etapa n / grava a pose atual na etapa n |
| `SALVAR` / `PADRAO` | grava na EEPROM / restaura o programa original |
| `XYZ x y z` / `IR` | calcula a cinemática inversa / executa |

### Teach-in: exemplo
```
TESTAR 2        (vai para DESCER_ORIGEM)
J E 2           (ajusta o ombro)
J D -3          (ajusta o cotovelo)
GRAVAR 2        (grava a pose; repita GRAVAR 3 para a etapa da garra fechada)
SALVAR          (mantém o ajuste depois de desligar)
```

---

## 6. Procedimento de teste (para o relatório)

1. Posicione o objeto na ORIGEM e marque a posição na mesa com fita.
2. Rode `VAIVEM 10`.
3. Copie as linhas `LOG;...` do Monitor Serial para uma planilha (separador `;`).
4. Registre: ciclos ok × abortados, tempo por ciclo, erro de posicionamento do objeto (régua, em mm, em relação à marca), objeto que escorregou ou caiu e a carga máxima testada (pese os objetos).
5. Descreva falhas e correções no registro de testes do relatório.

---

## 7. Limites conhecidos
- Servos sem realimentação: o Arduino conhece o ângulo **comandado**, não o real. Por isso a precisão depende da folga mecânica e da carga.
- Os limites de ângulo (`LIM_MIN`/`LIM_MAX`) são conservadores e devem ser ajustados após teste manual.
- As etapas de ORIGEM e DESTINO usam a mesma altura de pega, o que supõe que as duas posições estão na mesma superfície.
