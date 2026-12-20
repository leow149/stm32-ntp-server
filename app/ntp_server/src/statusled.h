#ifndef STATUSLED_H_
#define STATUSLED_H_

/* call once a second: green steady = GPS, green blinking = holdover/fallback, red = unsync */
void statusled_tick(void);

#endif /* STATUSLED_H_ */
