# Publication gate — review before setting repository Public

The repo is technically **prepared for GitHub publication as an educational simulation**. It is not a hardware-ready robot system. Before publishing, please personally check:

- [ ] I have reviewed the generated code and documentation, and I am comfortable presenting the 2026 reconstruction as AI-assisted work I have evaluated.
- [ ] The original Group 9 credits, project date and lecturer's name are accurate.
- [ ] The academic project/collaborator terms permit describing the problem and using the numeric parameters. The original team files and classmates' assets are **not** included here.
- [ ] The hypothetical 0.8 × 2.8 m wall is the intended example (the later summary's 7.0 m width is deliberately not adopted).
- [ ] The public README is not being used to imply a physical roller prototype, true KUKA model calibration, measured 2 N contact force, 9 kg payload testing or collision-safe execution.
- [ ] I have checked any external software/dependency/license notices that may apply to my distribution.
- [ ] I have not uploaded passwords, private data, paid PDFs, classmates' unpublished source, or restricted CAD/models.
- [ ] I confirmed the prepared GitHub account `Masoudzavi` is mine and tested all website links after deployment.
- [ ] I have run `python -m pytest` and `python -m wall_painting.release --out docs` successfully.

## Personalize before publishing

1. Choose a GitHub repository name, recommended: `robotic-wall-painting-simulator`.
2. Website and documentation links have been prepared for `Masoudzavi`. If the actual publishing account changes, replace all occurrences of `Masoudzavi` in this repository before publication.
3. Optionally add your LinkedIn, academic CV, or researcher ID (only confirmed links).
4. Set a clear GitHub repository description and topic tags.
5. Verify public attribution. If you need permission from teammates for releasing derivative source or figures, ask before setting the repo public.

## Publish

**GitHub web interface:** Create a new repository on github.com without a prebuilt README, then upload/unzip the repository contents with Git (recommended). See `GITHUB_SETUP.md` for the exact commands and the GitHub Pages Actions steps.

**The archive provided with this project is not itself a GitHub repository.** Unzip its contents, run `git init`, and push to GitHub when you've reviewed the publication gate.
