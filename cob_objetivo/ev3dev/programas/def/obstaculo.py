def obstaculo():
    dist_mm = S3.distance()  

    if dist_mm is not None and dist_mm < 60:
        mover_tras(rot = 360, v=-200)
        giro_90_direita()
        mover_frente(rot = 360*2, v=200)
        giro_90_esquerda()
        mover_frente(rot=360*4, v=200)
        giro_90_esquerda()
        mover_frente(rot=360*2, v=200)
        giro_90_direita()
