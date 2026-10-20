from concurrent.futures import ThreadPoolExecutor

import main
import sendCommandTomBot
import time
from HIDCommunicationHandler import HIDCommunicationHandler


def setup():
    
    handler = HIDCommunicationHandler()
    main.MBOT_COUNT = handler.mBots_nb
    
    for i in range(main.MBOT_COUNT):
        with ThreadPoolExecutor(max_workers=main.MBOT_COUNT) as executor:
            futures = [
                executor.submit(
                    sendCommandTomBot._dance_robot,
                    handler,
                    i,
                    sendCommandTomBot.forward,
                    sendCommandTomBot.backward,
                    0.5,
                    0.2,
                    main.MBOT_FORWARD_SPEED,
                )
            ]
            for future in futures:
                future.result()