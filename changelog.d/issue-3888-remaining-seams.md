### Changed (tests)

- **Test-seam fields for the other vendors**, issue #3888: the Allsky, Conditions, Deep Sky Dad, Gemini, GPhoto, Jackery, OpenWeather, Player One, PrimaLuceLab, QHY CFW3, remotealpaca, SVBONY, ToupTek (and so Altair), WandererAstro and WeeWX drivers keep their test hooks and thread factories as named fields of one struct per driver, reached through `seams_for_testing()`, as #3887 did for OnStep and QHY. The Gemini flat panels no longer share process-wide test hooks. No client-visible change; ConformU not re-run.
