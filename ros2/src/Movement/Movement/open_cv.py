import cv2
import numpy as np

# Inicializa a câmera
# Use 0 para a câmera padrão, se tiver mais de uma camera altere para 1, 2, etc...

def le_cor(cap, color_lower, color_upper):
# Captura um frame
    ret, frame = cap.read()
    original = frame
    if not ret:
        return False

    # Realiza algum processamento de imagem aqui.
    # ...
    frame = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)

    

    mascara = cv2.inRange(frame, color_lower, color_upper)

    contornos, _ = cv2.findContours(
        mascara, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
    )

    for cnt in contornos:
        # Ignora ruídos muito pequenos
        if cv2.contourArea(cnt) < 500:
            continue
        # Opção A: contornar exatamente o formato detectado (vermelho)
        cv2.drawContours(original, [cnt], -1, (0, 0, 255), 2)

    # Exibe o frame
    # cv2.imshow("Frame", mascara)
    cv2.imshow("Frame", original)
    cv2.waitKey(1)

    if(any(cv2.contourArea(cnt) > 500 for cnt in contornos)):
        return True



def semaforo():
    cap = cv2.VideoCapture(0)
    if not cap.isOpened():
        print("Erro: nao foi possivel abrir a camera.", flush=True)
        return

    green_lower = np.array([40, 80, 70])
    green_upper = np.array([80, 255, 255])

    print("Aguardando verde... Pressione Ctrl+C para cancelar.", flush=True)
    try:
        while True:
        if le_cor(cap, green_lower, green_upper):
            print("Anda Anda brrrrrr", flush=True)
            break
        else:
            print("Ta com nada", flush=True)
    except KeyboardInterrupt:
        print("\nCancelado pelo usuario (Ctrl+C).", flush=True)
    finally:
        cap.release()
        cv2.destroyAllWindows()
