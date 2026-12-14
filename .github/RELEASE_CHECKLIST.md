# v1.1.0 release checklist

## Before merging

- [ ] Verify the [group credits and publication permissions](../ATTRIBUTION.md) and the [historical errata](../docs/errata.md). Keep original shared files private.
- [ ] Confirm the [owner’s contribution](../README.md#my-contribution) and the scope of the software reconstruction.
- [ ] Check the vendored [KUKA model and licence](../third_party/kuka/README.md) against the pinned source.
- [ ] Follow the [reproduction instructions](../README.md#reproduce-the-study). Compare the [numerical report](../docs/v1_1_status.md), figures, data and sampled-motion limitations with the candidate.
- [ ] Verify Python 3.11 and 3.12 checks on the final candidate and obtain the owner’s approval for the merge.

## After merging

- [ ] Verify the merge commit, CI and GitHub Pages deployment.
- [ ] Check the live study and gallery at desktop and mobile widths, including all figures, controls, lessons and downloads.
- [ ] Check version consistency in pyproject.toml, CITATION.cff and CHANGELOG.md before tagging the verified commit. Preserve the archived v1.0-coursework-demo tag.
- [ ] Publish and verify the release notes, then update the featured project on the GitHub profile.
