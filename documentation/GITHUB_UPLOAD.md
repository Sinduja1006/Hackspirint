# Upload to GitHub

Your repository currently holds only `README.md`. The `README.md` in this package starts with
your original text, unchanged, and adds setup instructions below it. If you have edited the
repository since 26 December 2026, check for differences before committing.

## With Git (recommended: keeps hidden files such as .gitignore)

1. Install Git from https://git-scm.com and unzip `WildGuard.zip`.
2. In the folder where you unzipped it, run these one at a time:

       git clone https://github.com/Sinduja1006/Hackspirint

3. Copy everything inside `WildGuard/` into the new `Hackspirint/` folder
   (turn on "show hidden files" so `.gitignore`, `.gitattributes` and `.streamlit` are copied).
4. Then:

       cd Hackspirint
       git status
       git add .
       git commit -m "Add WildGuard simulation prototype"
       git push

`git status` should show `README.md` as modified and the rest as new. Nothing should be deleted.
GitHub will ask you to sign in the first time.

## Without Git

On the repository page choose **Add file > Upload files**, drag in the *contents* of the
`WildGuard` folder, and choose **Commit changes**. Check that folders kept their structure.
Hidden files may be left out; add `.gitignore` with **Add file > Create new file** if so.
