"""MaixVision project entry. Fixed task code 132; UART0 waits for the car's ASCII OK."""
from runtime import run

APP_MODE = "track_ok"  # Formal tracking is armed only by ASCII OK from the car.

if __name__ == "__main__":
    run(APP_MODE)
