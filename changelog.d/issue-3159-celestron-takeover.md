### Fixed (tests)

- The Celestron blocking GOTO tests now advance simulated time when the blocking caller is waiting. Under load an unrelated clock waiter could otherwise exhaust the driver's landing deadline before MoveAxis took ownership (#3159).
