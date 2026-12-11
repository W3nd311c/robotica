def giro_180():
    if MA and MB:
        MA.run_angle(frente, ROT_180, wait=False)
        MB.run_angle(tras, ROT_180, wait=True)
