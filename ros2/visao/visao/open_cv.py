import cv2

# Inicializa a câmera
# Use 0 para a câmera padrão, se tiver mais de uma camera altere para 1, 2, etc...
cap = cv2.VideoCapture(0)  

while True:
    # Captura um frame
    ret, frame = cap.read()

    if not ret:
        break

    # Realiza algum processamento de imagem aqui.
    # ...
    frame = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    # Exibe o frame
    cv2.imshow("Frame", frame)

    # Verifica a tecla 'q' para encerrar a captura
    if cv2.waitKey(1) & 0xFF == ord('q'):
        break

# Libera a câmera e fecha a janela
cap.release()
cv2.destroyAllWindows()


if __name__ == '__main__':
    pass
