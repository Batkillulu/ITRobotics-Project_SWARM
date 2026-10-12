import cv2


def main():
	camera = cv2.VideoCapture(0)
	if not camera.isOpened():
		raise RuntimeError("Could not open the camera. Check its connection and device index.")

	try:
		while True:
			success, frame = camera.read()
			if not success:
				print("Could not read a frame from the camera.")
				break

			cv2.imshow("Camera", frame)
			if cv2.waitKey(1) & 0xFF == ord("q"):
				break
	finally:
		camera.release()
		cv2.destroyAllWindows()


if __name__ == "__main__":
	main()
