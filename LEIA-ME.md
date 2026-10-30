# Arco — Kinect Air Mouse Final 1 (experimental)

Esta é a **versão completa do projeto-fonte**, combinando a base completa v16.2, o patch v17 e o patch Final 1. A Final 1 é experimental e o projeto continua em fase de correção de bugs, otimização e validação.

## O que mudou na Final 1

- O cursor e a calibração priorizam a ponta do indicador, sem exigir que os demais dedos sejam classificados corretamente.
- Modo de clique padrão: indicador + médio próximos = clique esquerdo.
- Indicador + médio + anelar agrupados = clique direito.
- Os modos Air Tap e Ambos continuam disponíveis.
- A linha v17 inclui recuperação/refinamento em segundo plano e associação dos landmarks recuperados ao `source_frame_id`; mantenha o cliente C# e o servidor Python compatíveis.

## Começar

1. Extraia o ZIP numa nova pasta.
2. Leia `DOCUMENTO-MESTRE-ARCO.md` para contexto, arquitetura, limitações e diretrizes de desenvolvimento.
3. Abra `kinect-src/KinectAirMouse.sln` no Visual Studio com os componentes de WPF/.NET Framework e Kinect SDK 1.8 instalados.
4. Selecione `Debug` + `x86`; execute **Clean Solution** e depois **Rebuild Solution**.
5. Se for necessário criar o ambiente Python, execute `INSTALAR-IA.bat` na raiz do projeto. O ambiente `.venv` não está incluído no ZIP.
6. Teste primeiro com o controle real do mouse desligado. Calibre a TV em modo **Duplicar** (`Win + P`) e valide os cliques simulados.
7. Ative o mouse real somente depois que os testes simulados estiverem consistentes.

## Estado de validação

O conteúdo inclui os fontes, instaladores e scripts de diagnóstico, mas esta entrega não foi compilada neste ambiente com Visual Studio + Kinect SDK 1.8 e não foi testada fisicamente no Kinect. A interface da linha v17 foi vista em execução nas capturas do usuário, mas isso não comprova todos os gestos da Final 1. O `Rebuild` e os testes dos novos gestos continuam pendentes de confirmação.

## Regras importantes

- O Kinect não deve ser reduzido a uma webcam genérica: combinar RGB, Depth e Skeleton quando os dados forem válidos e a implementação trouxer benefício.
- Não afirmar que a GTX 1650 é usada automaticamente pelo MediaPipe. Qualquer aceleração deve ser comprovada e medida.
- Não tratar Z relativo do MediaPipe como distância métrica.
- Não tratar erro de ajuste nos nove pontos como prova de precisão física nos cantos.
- A Final 1 é um rótulo de versão, não uma certificação de estabilidade. **O projeto permanece em fase de correção de bugs/otimização até que testes reproduzíveis provem o contrário.**
