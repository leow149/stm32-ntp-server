/* SPDX-License-Identifier: Apache-2.0 */
/* MCUboot image info and the confirm/revert logic of a freshly updated image. */
#ifndef FWUPDATE_H_
#define FWUPDATE_H_

#include <stdbool.h>

void fwupdate_init(void);          /* read + print the running image version and slot */
const char *fwupdate_image(void);  /* "major.minor.rev+build (slot n)", or "unknown" */
void fwupdate_tick(bool healthy);  /* once a second: confirm when healthy, else revert */

#endif /* FWUPDATE_H_ */
