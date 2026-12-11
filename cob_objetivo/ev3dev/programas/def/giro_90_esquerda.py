def giro_90_direita():
    if MA and MB:
        MA.run_angle(tras, ROT_90, wait=False)
        MB.run_angle(frente, ROT_90, wait=True)
