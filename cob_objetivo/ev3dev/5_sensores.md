# 5_SENSORES — nota sobre sensores I2C

Conteúdo integral da página https://dontpad.com/COB_OBJETIVO/EV3DEV/5_SENSORES, copiado em 10/12/2026. A página começa diretamente no item 3 — não há itens 1 e 2 nela.

3. "Plano B": O Sensor é mesmo I2C?
Olhe para a placa do seu sensor. Se você vir o chip PCF8574, ele é I2C. Se você vir apenas um chip comprido com muitos pinos (como o LM339 ou 74HC14), esse sensor não é I2C.

Se ele não for I2C, ele nunca vai funcionar com esses códigos. Ele precisaria de um conversor ou de uma ligação direta pino a pino.
