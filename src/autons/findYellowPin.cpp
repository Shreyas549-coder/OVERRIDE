#include "autons.h"
#include "robot.h"
#include "aiv.h"

void findYellowPin() {
    uint32_t lastReport = 0;
    while (true) {
        aivScanClasses();

        // Same lookup driveBackToPin() uses, wide open, so screen line 4 shows
        // whether the drive code would find the pin and where.
        double pcx = 0, pw = 0;
        aivFindPin(AIV_IMAGE_CENTER_PX, 1000.0, pcx, pw);

        const uint32_t now = pros::millis();
        if (now - lastReport >= 300) {
            lastReport = now;

            if (aivSeenCount == 0) {
                printf("AIV: no yellow detected\n");
                controller.print(0, 0, "Yel: none      ");
            } else {
                for (int i = 0; i < aivSeenCount; i++) {
                    printf("AIV yellow  x %d w %d h %d\n",
                            aivSeen[i].x, aivSeen[i].w, aivSeen[i].h);
                }
                controller.print(0, 0, "Yel n%d w%d    ", aivSeenCount, aivSeen[0].w);
            }
        }
        pros::delay(20);
    }
}