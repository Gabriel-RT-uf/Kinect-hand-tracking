# ARCO — Documento Mestre de Contexto, Arquitetura e Direção Técnica

**Projeto:** Arco / Kinect Air Mouse  
**Estado atual do código:** Final 1 experimental, construída sobre a linha v17  
**Fase atual:** correção de bugs, estabilidade, otimização e validação. Não considerar o projeto estável/final até que os testes abaixo o comprovem.  
**Objetivo deste documento:** permitir que outra IA ou desenvolvedor assuma o projeto sem perder as decisões, o histórico, as limitações conhecidas e a liberdade técnica solicitada pelo usuário.

> **Regra de confiabilidade:** separar fatos observados, hipóteses, alterações implementadas e resultados comprovados. Não declarar uma versão corrigida, estável ou mais rápida apenas porque o código parece correto.

---

## 1. Visão do produto

O Arco é uma aplicação desktop para controlar o cursor e executar cliques no Windows usando gestos feitos no ar diante de um Kinect para Xbox 360. A tela do notebook é normalmente duplicada numa TV usando `Win + P` → **Duplicar**. A experiência desejada é semelhante a uma interface holográfica: apontar para a tela move o cursor, e gestos simples permitem clicar sem precisar tocar na TV.

O objetivo não é apenas demonstrar landmarks numa câmera. O projeto precisa oferecer controle utilizável em aplicações comuns do Windows, com precisão razoável no centro e nos cantos, movimentos previsíveis, baixa latência e cliques sem falsos positivos.

### Prioridades do usuário

1. A ponta do dedo indicador controla o cursor.
2. O rastreamento não deve depender de reconhecer perfeitamente todos os outros dedos quando eles estão dobrados, sobrepostos ou parcialmente ocultos.
3. Os cliques devem ser fáceis de executar e não devem deslocar significativamente a mira.
4. O programa deve aproveitar os sensores especializados do Kinect — RGB, profundidade baseada em infravermelho e esqueleto/contexto corporal quando disponíveis — e não transformar-se numa solução exclusivamente de webcam genérica.
5. Deve minimizar travadas, atrasos, tremores e trocas inesperadas de mão.
6. O código deve ser corrigido e otimizado proativamente. O usuário autorizou ampla liberdade técnica para propor e implementar melhorias, preservando o objetivo do projeto e evitando regressões desnecessárias.

## 2. Hardware e ambiente

### Hardware informado

- Notebook AMD Ryzen 5 3850H, 16 GB RAM.
- GPU NVIDIA GeForce GTX 1650.
- Microsoft Kinect para Xbox 360, Kinect v1, modelo identificado como 1414.
- RGB: 640 × 480, configuração de até 30 FPS.
- Depth: 320 × 240, configuração de até 30 FPS.
- TV à frente do usuário, com o Kinect montado próximo à TV e apontado para a área de interação. O enquadramento real mostra a TV em perspectiva oblíqua.

### Software

- Aplicação C# WPF.
- Kinect for Windows SDK 1.8.
- Projeto .NET Framework; instruções anteriores usam `Debug + x86`.
- Processo local Python persistente com MediaPipe Hands.
- Cliente C# e servidor Python comunicam-se por pipes do processo local.

A GTX 1650 não ativa automaticamente a GPU no MediaPipe. Qualquer uso de GPU precisa de backend/runtime compatível, configuração explícita e medição no Windows real. Não prometer aceleração só porque a GPU está presente.

## 3. Histórico de desenvolvimento e lições

### v1–v12: heurísticas de Depth

As primeiras versões tentavam reconhecer mãos/dedos sobretudo pela profundidade do Kinect. Na utilização foram observados falsos positivos em braços, camisetas, peito, móveis e objetos; instabilidade do esqueleto; dificuldade de separar cinco dedos a distâncias de trabalho; e filtros temporais que podiam apagar movimentos rápidos.

Conclusão prática: o Depth isolado não foi robusto o suficiente para ser o detector principal dos dedos nesse cenário. Isso não torna o Depth inútil: ele continua valioso para medir distância física quando existem pixels válidos.

### v13: RGB + MediaPipe

O sistema passou a utilizar o RGB do Kinect e MediaPipe Hands para estimar 21 landmarks. A aplicação continuou em C# WPF e passou a usar um processo Python persistente, evitando iniciar Python a cada quadro. Houve problemas de instalação que foram corrigidos numa etapa posterior.

### v14: arquitetura híbrida

A arquitetura combinou o detector visual de landmarks, o Depth como fonte complementar, o pipeline C# de cursor/gestos e a calibração projetiva de nove pontos. O protocolo de comunicação usa cabeçalho binário na entrada e registros textuais na saída. A versão possuía um rastreador secundário que podia processar recortes de imagem para recuperar mãos difíceis de detectar.

Foram identificados problemas de seleção da mão e de histórico do Air Tap. Os instaladores de IA existiam no pacote v14 analisado; não presumir que faltavam sem inspecionar o pacote em uso.

### v15: ajustes incrementais

A versão preparou ajustes para seleção/continuidade da mão, janela temporal do Air Tap e recuperação. O pacote foi entregue, mas o estado de cada comportamento depende de qual pasta e executável o usuário realmente utilizou. Não inferir que todo recurso foi validado só porque está no código.

### v16.2: correções experimentais

A proposta incorporou geometria 2D/3D para classificar dedos, sinal do Air Tap baseado na profundidade absoluta da ponta quando disponível, uma aproximação de mira pré-toque e ajustes ao tratamento de erros do cliente/servidor.

O Depth absoluto é conceitualmente mais apropriado do que a diferença palma–ponta para detectar uma mão inteira avançando. O Z do MediaPipe é relativo e não pode ser tratado como distância absoluta em metros ou milímetros. As regras geométricas e os limiares continuaram exigindo validação no Kinect real.

### v17 experimental: recuperação por worker e medições

A v17 mudou o servidor Python para processar refinamento/recuperação por recortes em thread separada, com fila limitada e cache de resultados. O protocolo registra o `source_frame_id` da mão recuperada para relacionar os landmarks ao quadro RGB/Depth de origem. O cliente C# foi atualizado para interpretar esse contrato. Também foram incluídos controles por variáveis de ambiente, medição de idade do resultado/latência e erro individual dos nove pontos de calibração.

A v17 foi aberta no ambiente real do usuário: as capturas mostram a interface em execução e métricas de processamento. Isso confirma que pelo menos uma build da linha v17 iniciou, mas não prova que todos os gestos passaram nos testes.

### Final 1 experimental: indicador prioritário + clique por contato

A Final 1 é um patch aplicado à linha v17, não uma declaração de estabilidade final. As alterações centrais são:

- Cursor e calibração priorizam a ponta do indicador (landmark 8) sem exigir classificação correta dos outros quatro dedos.
- O modo de clique padrão é por contato entre dedos.
- **Clique esquerdo:** aproximar indicador + médio.
- **Clique direito:** agrupar indicador + médio + anelar.
- O Air Tap anterior continua selecionável; há também modo combinado.
- O contato precisa ser confirmado em resultados novos e fica travado até que os dedos se afastem, para limitar repetição.

O MediaPipe ainda precisa detectar a mão e estimar landmarks válidos; o software não consegue saber com certeza a posição real de uma ponta totalmente ocluída ou fora do enquadramento. Os limiares do novo gesto são iniciais e podem precisar de calibração.

**Validação da Final 1:** o patch foi preparado e a estrutura XML/XAML e balanceamento estático foram verificados, mas não há confirmação fornecida pelo usuário de que a Final 1 tenha concluído `Rebuild` ou passado pelos testes físicos. Não marcar como testada até essa confirmação.

## 4. Estado observado no setup real

As capturas do usuário mostram:

- A TV aparece predominantemente roxa no mapa de Depth. Na implementação, roxo pode representar pixels sem profundidade válida. Isso não prova que a TV esteja a menos de uma distância específica; pode envolver alcance, superfície, reflexos infravermelhos ou ângulo.
- Em uma captura, a palma foi medida pelo Kinect em aproximadamente 1,64 m e o esqueleto estava indisponível, apesar de a opção `Seated skeleton` aparecer marcada numa das telas. A disponibilidade do esqueleto deve ser tratada como uma condição em tempo real.
- O centro do cursor parece mais preciso do que os cantos, segundo o usuário.
- O usuário relata tremores, perdas/interpretações incorretas de mão à distância e travadas bruscas.
- Uma captura da linha v17 mostrou aproximadamente `Entrada 29,9 FPS`, `IA 195,8 ms`, `atraso 360 ms`, `stride 4`, modelo principal `1`, zoom `0`/desligado e a mensagem de landmarks atrasados. Outra captura, feita em outro instante, mostrou valores diferentes. São observações pontuais, não um benchmark controlado.

Não concluir que todo o atraso vem do zoom: houve uma captura com latência elevada mesmo com o indicador de zoom desligado. A medição precisa distinguir tempo de inferência, idade do resultado, atraso de recuperação e comportamento do cursor.

## 5. Arquitetura atual

### Caminho de dados

1. Kinect fornece RGB, Depth e Skeleton.
2. C# copia os dados para buffers próprios e mantém a interface WPF.
3. Quadros RGB são enviados a um processo Python persistente.
4. MediaPipe Hands retorna até duas mãos e 21 landmarks por mão.
5. O cliente C# associa o quadro de resultado à submissão e aos snapshots de Depth.
6. O cursor usa a ponta do indicador, passa pela calibração e pelo filtro One Euro.
7. A lógica de clique decide se um gesto válido ocorreu.
8. Os eventos reais de mouse só devem ser emitidos quando o controle estiver habilitado.

### Protocolo

Entrada do Python: cabeçalho binário little-endian com `frame_id` e tamanho do payload, seguidos por imagem BGRX/BGRA de 640 × 480 × 4 bytes.

Saída para C#: linha delimitada por ponto e vírgula com identificador do quadro, número de mãos, tempo principal de inferência, flag de zoom e registros das mãos. Na linha v17, cada registro de mão inclui `source_frame_id`; o cliente atualizado deve ser mantido junto ao servidor atualizado.

Não substituir apenas o servidor ou apenas o cliente quando o contrato de dados mudar.

### Sensores e coordenadas

- RGB/MediaPipe: informação visual para localização da mão e landmarks.
- Kinect Depth: profundidade métrica em pixels válidos, normalmente milímetros.
- Z do MediaPipe: relativo; não é profundidade absoluta.
- Skeleton: contexto corporal se disponível e corretamente associado/projetado para a imagem.
- Calibração projetiva de nove pontos: transforma coordenadas do indicador em coordenadas normalizadas da tela.

O SDK não deve ser presumido como oferecendo um fluxo infravermelho bruto independente só porque o Kinect usa infravermelho para produzir Depth. Verificar as APIs realmente disponíveis antes de implementar uma dependência desse tipo.

## 6. Problemas em aberto

### 6.1 Reconhecimento do indicador

Ao girar a mão ou apontar o dedo na direção da câmera, os outros dedos podem ficar ocultos e os landmarks estimados podem tornar-se incertos. O cursor deve priorizar a posição e a estabilidade do landmark 8, sem exigir contagem correta dos cinco dedos. Entretanto, se o próprio landmark do indicador for inválido, o cursor deve pausar de forma segura em vez de usar uma posição antiga indefinidamente.

### 6.2 Latência e travadas

A thread assíncrona reduz o bloqueio do caminho principal em alguns cenários, mas o processamento secundário ainda pode competir pela CPU. A latência observada na v17 chegou a aproximadamente 195,8 ms de inferência e 360 ms de idade total numa captura, mesmo com zoom não indicado como ativo naquele instante. É necessário medir e investigar sem assumir causa única.

### 6.3 Precisão nos cantos

O erro médio de calibração é calculado nos pontos usados para ajustar a homografia; não é uma prova independente da precisão real. Avaliar os quatro cantos e pontos intermediários. Investigar perspectiva, distância da mão ao sensor, tremor dos landmarks e extrapolação para além dos pontos de captura.

O `ScreenCalibrationModel` da linha atual está estruturado em torno de nove pontos; calibração de 12/16 pontos exige mudanças explícitas na captura, no modelo, na persistência e nos testes.

### 6.4 Cliques por contato

Contato indicador+médio deve gerar um clique esquerdo; agrupamento indicador+médio+anelar, um clique direito. O gesto deve produzir um único clique por ciclo de contato, exigir afastamento antes de rearmar e não operar sobre landmarks atrasados. A calibração e o movimento do cursor não devem depender da classificação perfeita dos demais dedos.

### 6.5 Air Tap

O caminho métrico usa a mudança temporal da profundidade absoluta do indicador e procura detectar avanço/retorno. Não tratar o Z relativo do MediaPipe como substituto da profundidade física. Se o Depth faltar, o Air Tap pode não ter sinal utilizável; qualquer fallback óptico deve ser um algoritmo separado, com unidades e validação próprias.

### 6.6 Left/Right e Skeleton

A confiança do rótulo Left/Right do MediaPipe é confiança de handedness, não certeza universal de que foi escolhida a mão física correta. O esqueleto pode ajudar com posição dos ombros se os joints forem utilizáveis, mas a integração deve ser implementada e testada explicitamente no caminho IA.

## 7. Diretivas de trabalho para outras IAs

### 7.1 Autonomia técnica

O usuário concede ampla liberdade para inspecionar, propor e implementar melhorias. Não se limitar a executar instruções literais: buscar erros, ineficiências, riscos e oportunidades que ainda não foram relatados. Corrigir a causa raiz em vez de esconder sintomas com limiares aleatórios.

É permitido propor algoritmos novos, refatorações, mudanças de arquitetura e experimentos A/B. Para alterações pequenas e reversíveis dentro do objetivo, não é necessário pedir permissão a cada passo. Pedir esclarecimento quando uma decisão mudar significativamente o produto, introduzir custos/serviços externos, exigir dependências difíceis ou remover uma funcionalidade importante.

### 7.2 O Arco não deve virar apenas uma webcam genérica

Usar RGB para landmarks, Depth para distância física quando válido e Skeleton/contexto corporal quando ajudar. Avaliar os fluxos especializados do Kinect e o mapeamento RGB–Depth. Se um fluxo não estiver exposto no SDK utilizado, documentar a limitação; não fingir que existe nem substituir silenciosamente o sistema todo por uma webcam.

### 7.3 Buscar otimização contínua

Investigar CPU, memória, cópias de imagem, filas, locks, GC, taxas de submissão, inferência, recortes, pipeline de cursor e entrega de eventos ao Windows. Medir cada etapa antes de otimizar. Comparar tempos antes/depois nas mesmas condições, registrar picos e percentis quando possível, e medir conjuntamente latência, precisão, perda de mão e falsos cliques.

Exemplos como “reduzir 200 ms para 80 ms” são metas para investigar, não resultados garantidos. Não usar a média isolada de inferência como se fosse toda a latência percebida.

### 7.4 GPU e modelos alternativos

Pesquisar alternativas locais e APIs/modelos diferentes se houver indicação de que o modelo atual é um gargalo. A GTX 1650 não ativa GPU automaticamente no MediaPipe Solutions. Uma migração para Tasks API, outro runtime ou um modelo diferente deve ser comparada A/B no Windows real, incluindo dependências, parser, estabilidade e precisão.

Primeiro medir o modelo atual e testar `model_complexity=0` e os parâmetros reversíveis disponíveis. Depois decidir se a migração para GPU compensa.

### 7.5 Corrigir sem causar regressões

- Preservar cópias da versão de referência.
- Preferir patches pequenos e reversíveis.
- Manter instaladores e ambiente `.venv` que já funcionam.
- Preservar calibração, identificadores de quadros e compatibilidade do protocolo.
- Quando o protocolo mudar, atualizar cliente e servidor juntos.
- Não remover recuperação ou validações de segurança só para reduzir números de latência.
- Não deixar botões de mouse pressionados em perdas de rastreamento, reset ou encerramento.
- Manter o controle real do mouse desativado durante os testes iniciais.

### 7.6 Evidência necessária para declarar sucesso

Separar quatro estados: (1) inspeção estática, (2) testes automatizados/sintéticos, (3) compilação com SDK correto e (4) teste físico com Kinect/TV. Não afirmar que uma versão foi compilada ou testada fisicamente se isso não ocorreu.

Para cada alteração significativa registrar: observação, hipótese, mudança aplicada, resultado esperado, resultado observado e pendências. Uma hipótese de uma IA não se transforma em fato do projeto sem evidência.

## 8. Plano de trabalho recomendado

1. Validar a Final 1 com `Clean`/`Rebuild` e teste de cliques simulados.
2. Testar indicador prioritário em posições frontais, laterais e com outros dedos dobrados/ocultos.
3. Testar contato de dois dedos e agrupamento de três dedos, confirmando um clique por gesto e rearme após afastamento.
4. Medir latência em intervalos repetidos, distinguindo inferência, idade do resultado, recuperação, FPS e stride.
5. Investigar a latência persistente mesmo sem zoom ativo; testar modelo principal de complexidade 0 de maneira reversível.
6. Medir a precisão no centro, bordas, cantos e pontos intermediários da TV. Só então ajustar filtros ou ampliar a calibração.
7. Avaliar uso de Skeleton para desambiguar a mão quando houver joints confiáveis.
8. Só após essas medições avaliar uma migração do modelo/runtime para GPU ou outro detector.

## 9. Critérios de validação

| Área | O que verificar |
|---|---|
| Instalação | Python do ambiente e MediaPipe iniciam; servidor emite `READY`. |
| Protocolo | Cliente interpreta respostas de zero, uma e duas mãos e `source_frame_id` corretamente. |
| Indicador | Cursor acompanha a ponta com outros dedos dobrados/ocultos, sem seguir landmarks antigos indefinidamente. |
| Contato esquerdo | Indicador+médio gera exatamente um clique simulado por aproximação. |
| Contato direito | Indicador+médio+anelar agrupados gera exatamente um clique simulado por aproximação. |
| Rearme | Manter dedos juntos não repete; separar e reunir permite novo clique. |
| Air Tap | Se ativado, avanço/retorno gera no máximo um clique e usa sinal físico válido. |
| Calibração | Nove alvos capturados; medir erro do ajuste e testar fisicamente pontos independentes. |
| Latência | Registrar entrada FPS, inferência, idade/atraso, stride, zoom, complexidade e picos. |
| Segurança | Mouse inicia desativado e cliques ficam suspensos quando os landmarks estão atrasados. |
| Compilação | Clean/Rebuild com Visual Studio, .NET Framework e Kinect SDK compatíveis. |
| Hardware | Teste físico com Kinect conectado, TV duplicada e movimentos reais. |

## 10. Adendo de estado do projeto — obrigatório

**A partir da Final 1, o Arco está em fase de correção de bugs, otimização e validação, até que evidências de testes demonstrem estabilidade suficiente para mudar esse estado.** O nome “Final 1” é apenas a identificação de uma etapa de desenvolvimento; não significa versão final, estável ou pronta para uso sem supervisão.

A próxima IA deve assumir que podem existir bugs não descobertos. Deve procurar ativamente falhas de lógica, estados inconsistentes, erros de geometria, atrasos, ineficiências, regressões e problemas de protocolo. Deve corrigir e otimizar o que conseguir validar, entregando um registro curto de mudanças e testes. Não deve partir da premissa de que a última versão está correta só porque ela executa ou porque outra IA afirmou que está pronta.

O critério para sair da fase de correção não é o número da versão: é o resultado reproduzível de compilação, testes dos gestos, precisão na tela, estabilidade de rastreamento, latência e segurança.

**Princípio central:** dar liberdade técnica para melhorar significativamente o Arco, mas fundamentar as decisões em código inspecionado, medições e testes — preservando o Kinect e o objetivo do usuário.
