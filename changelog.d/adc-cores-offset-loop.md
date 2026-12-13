Fixed:

- System > Self-cal with ADC cores On no longer fails with "ADC offsets of mode N did not converge" on a DHO924S: the
  loop that trims the cores' offsets swung for ever because the cores are coupled; it now halves a core's step when
  its error changes sign and has 40 rounds
  ([self-cal](docs/protocols/self-cal.md)) (unit).
