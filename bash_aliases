
# TODO TODO TODO make sure all reused names are at least given local scope

# TODO TODO maybe modify how all aliases (+ maybe fns?) are defined in here, so
# that warnings get printed (when ~/.bashrc (and thus this) is sourced) in cases
# where one of my definitions shadows something, so that i can change the name

# TODO maybe something to print a reminder for any aliased command?
# like (per alias) once within a session maybe? or once per reboot?

# TODO TODO some command to search the targets of all aliases (+ fns?) for some
# pattern (like 'git'), to print the aliases (+ fns?) (i.e. that use that
# command)
# (delete other comment about this if i can find it / if it still exists
# somewhere below)

# TODO try to improve git diff autocomplete (so it only completes files
# that are different. i.e. those that would show up in red in git status)

# TODO store state of the path of the cwd of the most recent active terminal,
# so new terminals can cd right there with some shortcut

# Takes one argument, a string to start the prompt with.
# TODO option to require enter press?
function confirm() {
    # https://stackoverflow.com/questions/1885525
    read -p "$1? (y/n) " -n 1 -r
    echo # (optional) move to a new line
    if [[ $REPLY =~ ^[Yy]$ ]]; then
        # 0 is True in BASH
        return 0
    else
        return 1
    fi
}

# https://stackoverflow.com/questions/4023830
function verlte() {
    # I just split up his original command like this because it doesn't screw up
    # my syntax highlighting in the rest of the file.
    local rhs="`echo -e "$1\n$2" | sort -V | head -n1`"
    [ "$1" = "$rhs" ]
}
function verlt() {
    [ "$1" = "$2" ] && return 1 || verlte $1 $2
}
#verlte 2.5.7 2.5.6 && echo "yes" || echo "no" # no
#verlt 2.4.10 2.4.9 && echo "yes" || echo "no" # no
#verlt 2.4.8 2.4.10 && echo "yes" || echo "no" # yes
#verlte 2.5.6 2.5.6 && echo "yes" || echo "no" # yes
#verlt 2.5.6 2.5.6 && echo "yes" || echo "no" # no

function git_commit_add() {
    # TODO delete after debugging
    echo "CHECK THAT LOGGED COMMIT MESSAGE IS ACTUALLY WHAT YOU WANT"
    #

    # TODO if possible, find some way to see if raw command that was entered to
    # trigger this fn contains characters that bash would need escaped to have
    # them preserved in the commit message (" and ' for instance, it seems),
    # and warn / fail if we have them, or use the raw command to insert them
    # escaped as appropriate
    # TODO or maybe just assert that the # of args passed in is 1, forcing the
    # message to be specified w/ some kind of quotes already around it?

    # I wasn't able to find cases where any of these actually made a difference.
    #local args="$(echo "$@" | sed -e 's/"/\"/g')"
    #echo $@
    #echo "\$@: $@"
    #echo "args: $args"
    git commit -am "$@"
}

# for aliases where the arguments should go in the middle
function ltx() {
    FILE=$1
    PREFIX=${FILE%%.*}
    latex $1
    RET=$?
    rm "$PREFIX.log"; rm "$PREFIX.aux"
    if [ $RET -eq 0 ]; then
        dvipdfm $PREFIX.dvi; rm "$PREFIX.dvi"
        xdg-open $PREFIX.pdf
    fi
}

function gtest() {
    mkdir test
    cd test
    # TODO only continue if worked / warn
    cp -i ~/src/gtest_template/test/* .
    # TODO only continue if in git repo
    git submodule add git@github.com:google/googletest.git gtest
    #GITROOT=`git rev-parse --show-toplevel`
    #pushd .
    #cd $GITROOT
    # i guess you don't actually need to do these two when you first add it?
    # just on later clones? and is updated needed? (need to make a new commit if
    # it changes?)
    #git submodule init
    #git submodule update
    #popd
}

# Accepts one argument, a string to be eval'd as a command.
# Echos both stdout and stderr from original command to stdout.
# Exists because out="$(<cmd> 2>&1)" does not capture stderr.
# https://stackoverflow.com/questions/13806626
# WARNING: not sure this works too well...
#function stderr_too() {
#    echo "CMD: \"$1\""
#    TMP=$(mktemp)
#    echo "TMP: $TMP"
#    var=$(eval $1 > "$TMP" 2>&1)
#    eval_exit_code="$?"
#    cat "$TMP"
#    rm "$TMP"
#    return $eval_exit_code
#}


# Use like:
# ```
# if _check_one_nonexistant_arg "$@"; then
#     <what to do if validation was successful>
# fi
# ```
#
# ...or:
# ```
# if ! _check_one_nonexistant_arg "$@"; then
#     return 1
# fi
# ```
#
# Above syntax options work at least in the called-from-within-a-function case.
function _check_one_nonexistant_arg() {
    if [ "$#" -ne 1 ]; then
        # TODO TODO TODO fix so it actually reports function name if possible
        # currently it reports 'bash' (as $0). probably same below.
        #echo "Usage: $0 FILE_TO_MAKE" >&2
        echo "must pass single non-existant filename"
        return 1
    elif [ -e "$1" ]; then
        echo "'$1' already exists"
        return 1
    fi
    return 0
}

# See comments above previous function `_check_one_nonexistant_arg` for appropriate
# syntax when using this.
function _check_one_nonexistant_dir_arg() {
    if [ "$#" -ne 1 ]; then
        echo "Usage: $0 DIRECTORY_TO_MAKE" >&2
        return 1
    elif [ -d "$1" ]; then
        echo "directory '$1' already exists"
        return 1
    fi
    return 0
}

# This is intended to return 0 (for True, because BASH) if the function is
# called from within EITHER a normal virtual environment OR a conda environment.
function in_virtual_env() {
    # From combining two parts of Victoria Stuart's answer here:
    # https://stackoverflow.com/questions/1871549
    # to also support conda environments (which might all be included in first case)
    # TODO see same link for how to generalize the below line to not err in some earlier
    # versions of python
    if [ -n "$CONDA_DEFAULT_ENV" ]; then
        return 0
    elif [ -n "$VIRTUAL_ENV" ]; then
        return 0
    fi

    # Contains both commented attempt and solution I ended up using:
    # https://stackoverflow.com/questions/15454174

    # Assuming that this will always work in the case where we ARE in some
    # kind of virtual env, because AFAIK, 'python' is always pointing to the
    # venv python in any kind of venv (including conda ones).
    # Will just let this fail if no python available.

    # This came from a comment by BrendanSimon on kjo's answer.
    # May have some edge cases, as the comment didn't get much scrutiny...
    # This at least seems to work correctly (w/ error check after) for the
    # python3.6 venv and conda base env on blackbox (May 2020).
    IN_VENV=$( python -c 'import sys ; print( 0 if sys.prefix != sys.base_prefix else 1 )' 2>/dev/null )
    if ! [ "$?" -eq 0 ]; then
        # Presumably the python check erring means we are NOT in a venv...
        # 1 for False here (b/c BASH)
        return 1
    fi
    return $IN_VENV

    # didn't work w/ python3.6 venv created w: python -m venv venv
    #IN_VENV=$(python -c 'import sys; print ("1" if hasattr(sys, "real_prefix") else "0")')

    # didn't seem to be set by conda
    #if [[ "$VIRTUAL_ENV" != "" ]]; then
}

# TODO maybe i want to change this to ".venv" or (if one exists)
# a widely accepted convention here
export DEFAULT_VENV_NAME="venv"
# So uv projects also use ./venv rather than ./.venv (relative paths are resolved
# against the project root). uv has no pyproject.toml/uv.toml setting for this.
export UV_PROJECT_ENVIRONMENT="$DEFAULT_VENV_NAME"

# This SO post explains using parens rather than curly braces to enclose
# function body, so function will be evaluated in subshell, and I can use
# shopt to only change opions for the subshell.
# https://stackoverflow.com/questions/12179633
# TODO may need to rename this if this ends up shadowing some executable i use
# (maybe better to just do that now, if i'm only going to use through alias anyway...)
# TODO what was the case i found regarding conda where this was not idempotent
# (it didn't seem to refuse activating when some [conda?] thing was already active, i
# think. maybe it was on atlas 18.04 reinstall where i encountered it.)
function activate() {
    # If a virtual env is already active, just notify and exit.
    # Originally I was thinking of not notifying, but I don't want this to
    # create hard-to-debug situations down the line.
    if in_virtual_env; then
        echo "Some virtual environment already active"
        return 3
    fi

    # TODO TODO also support conda envs in single-positional-argument-passed case
    # (maybe following any existant directories of same name [but warning about
    # collision] if both are found)
    # (though we do have the alias 'ca' too currently...)

    out=$(
    shopt -s dotglob
    shopt -s nullglob

    if [ -z "$1" ]; then
        possible=(*/bin/activate */Scripts/activate)
    else
        # TODO fail w/ error message if $1 is not directory
        possible=($1/*/bin/activate $1/*/Scripts/activate)
    fi

    if [ "${#possible[@]}" -eq 0 ]; then
        # This nowarn option is so far only set when `activate` is called from
        # my `pyp` function.
        if [ -z "$nowarn" ]; then
            # TODO maybe also print paths that were searched here / globs
            echo "No virtual env activation scripts found."
        fi
        return 1
    elif [ "${#possible[@]}" -eq 1 ]; then
        echo "${possible[0]}"
        return 0
    else
        echo "Too many (${#possible[@]}) virtual env activation scripts found!"
        printf '%s\n' "${possible[@]}"
        return 2
    fi
    )
    subshell_exit_code=$?
    #echo "subshell_exit_code=$subshell_exit_code"
    # This return code means we can expect the output to be a filename.
    if [ "$subshell_exit_code" -eq 0 ]; then
        echo "Sourcing activation script found at: ${out}"
        source "$out"
        return 0
    else
        if [ -n "$out" ]; then
            printf '%s\n' "$out"
        fi

        # TODO maybe pass extra args through to activate function, so they can
        # be passed to the venv creation in this case?
        if [ "$subshell_exit_code" -eq 1 ]; then
            # Because otherwise some kind of operations are still carried out,
            # but I'm not sure whether it will effectively clear an environment
            # that has already had stuff installed into it (or not).
            if [ -d "$DEFAULT_VENV_NAME" ]; then
                printf "Would have made virtual env at $DEFAULT_VENV_NAME, "
                printf "but it already exists!\n"
                return 4
            fi
            # uv picks a Python satisfying the project's requires-python /
            # .python-version (downloading it if needed), which system python3 might
            # not.
            if [ -f uv.lock ] && [ -x "$(command -v uv)" ]; then
                echo "Making virtual env with 'uv sync'"
                uv sync && activate
                return
            fi
            # TODO make allow an env var to force one way or the other, without
            # prompting
            # TODO TODO just print after we decide on other args, and print full
            # command then... (or just don't print?)
            printf "Making virtual env with 'python3 -m venv "
            printf "$DEFAULT_VENV_NAME'\n"

            # TODO maybe test for 18.04 or similarly broken systems, maybe some
            # settings I broke myself through using my 18.04 setup?
            # TODO maybe test if python3 -m pip works first or something,
            # otherwise do bootstrapping?
            # TODO or maybe check pip version in venv and upgrade if it's too
            # low? (prompt to enable this behavior?)

            # NOTE: I'm not sure if there are some cases where leads to an
            # environment without a usable pip, BUT this was necessary to make a
            # virtual environment in 18.04 that used my user python3 pip, which
            # I had just upgraded via "pip install --upgrade pip" (outside of a
            # venv). Otherwise, with or without --system-site-packages, the
            # venv used the older pip that was installed before (9.0.1).
            # TODO find solution for NOT --system-site-package case. turns out
            # this only works there... (low priority cause just always upgrading
            # pip now)
            #local extra_venv_flags="--without-pip"
            local extra_venv_flags=""

            # TODO TODO accept (-n / -y) flags to answer this in advance?
            # some env var? another alias? ([an / ay] or maybe sa for w/
            # system [as is some system thing]?)?
            if confirm "Make venv with --system-site-packages?"; then
                #extra_venv_flags="${extra_venv_flags} --system-site-packages"
                extra_venv_flags="--system-site-packages"
            fi

            # TODO maybe refactor so same command used to print is eval-ed
            # to create the venv...

            # python3 because this isn't supported with python 2, which might
            # be what "python" refers to in some places.
            python3 -m venv $DEFAULT_VENV_NAME $extra_venv_flags
            venv_exit_code=$?
            if ! [ "$venv_exit_code" -eq 0 ]; then
                printf "Creating virtual env failed with exit code: "
                printf "$venv_exit_code\n"
            else
                # TODO could maybe refactor so searching code is its own fn
                # (probably use parens rather than curly for fn body so shopt
                # still works), so that i can call it w/ a lower number of paths
                # (we know which parent dir, just not whether 'bin' or 'Scripts'
                # in the second level here...)
                # (doesn't matter much though)

                # Assuming this will succeed (and will not recurse further)
                # (it should succeed, given we just made it...)
                activate

                # TODO maybe just print last line of this output?
                # Mostly for the case were we are using one of the Ubuntu system
                # pythons, with their perpetually out of date pips.
                pip install --upgrade pip

                # TODO TODO maybe prompt to install ipdb? or just do it?

                #local venv_pip_ver=`pip --version | awk '{print $2}'`
                #echo $venv_pip_ver
                ## Some what arbitrary cutoff between 9.0.1 (stock 18.04 system
                ## python3 pip) and latest pypi version (as of 2020-08-13) of
                ## 20.2.2
                #if verlt $venv_pip_ver 18.0.0; then
                #    pip install --upgrade pip
                #fi
            fi
        fi

        # TODO this work to return diff numbers, or is this treated like a
        # string, and is that bad here?
        # TODO test that the 1 and 2 are preserved, and check they are treated
        # just like the 0 in the "return 0" above!
        return $subshell_exit_code
    fi
}

# It's important this is not named "deactivate", as basically all venv tools
# will probably shadow anything with that name when they activate an
# environment.
function my_deactivate() {
    # This just seems to be the name of the active environment.
    # https://stackoverflow.com/questions/51266880
    if [ -n "$CONDA_DEFAULT_ENV" ]; then
        conda deactivate
        return 0
    fi

    local deactivate_type="$(type -t deactivate)"

    if ! [ "$?" -eq 0 ]; then
        echo "No virtual environment active"
        return 0
    fi

    # This is the type I got for deactivate when in a venv created like:
    # python3 -m venv venv  (w/ Python 3.6)
    if [ "$deactivate_type" == "function" ]; then
        # TODO if there are some conda versions where this will also be a fn,
        # maybe test for them (having an active env in current shell) some other
        # way
        deactivate
    else
        >&2 echo "In my_deactivate, unexpected deactivate type: $deactivate_type"
        return 1
    fi
}

# Using this to overload the 'd' alias, to have more functionality on my one
# character aliases. We can always tell it's intended to be 'deactivate', if
# there are no arguments.
function diff_or_deactivate() {
    if [ "$#" -eq 0 ]; then
        my_deactivate
    else
        diff "$@"
    fi
}

# `hub` also uses this
export GITHUB_USER="tom-f-oconnell"
# Just setting this for possible `hub` benefit now, though it still requires
# password on first use...
export HUB_PROTOCOL="ssh"

# `clone` (below) will use earlier entries in this array first.
declare -a MY_GITHUB_ACCOUNTS=($GITHUB_USER "ejhonglab")
export MY_GITHUB_ACCOUNTS

# TODO TODO try to get tab completion (on top of any existing, if there, and if
# modifying it like this is possible) for hub organization (from
# MY_GITHUB_ACCOUNTS, if not directly from github.com) and for repos within them
# TODO TODO or at least make an alias to make repos w/ current dir name w/
# different github user / org (maybe just one alias to do this for ejhonglab)
# TODO something like hub create ejhonglab/"$(basename `pwd`)"

# TODO make fn gitproj/ghproj/gproj/gpr or something to do this, but without
# expecting it to be a python project
function pyp() {
    if _check_one_nonexistant_dir_arg "$@"; then
        # TODO if hub exists, maybe ensure no (non-empty) project of same name
        # already on your github here, before anything else happens
        # (and fail or warn / prompt to clone?)

        mkdir $1
        cd $1

        # TODO maybe replace w/ a test that would also catch aliases?
        # `type` / some custom thing
        if [ -x "$(command -v python3)" ]; then
            # TODO generalize to also test if the corresponding layout
            # defininition for the line below exists in ~/.direnvrc (maybe check
            # through direnv though, rather than checking line)
            # TODO maybe also / instead, check if hook is active
            try_direnv=1
            if [ "$try_direnv" -eq 0 ] && [ -x "$(command -v direnv)" ]; then
                if confirm "Make .envrc to start venv?"; then
                    echo "layout python-venv" > .envrc
                    # TODO maybe conda deactivate first (if applicable)? (why
                    # would i want to deactivate, again? conda specific of all
                    # venvs)
                    direnv allow
                    # TODO need to do anything else so it's actually activated?
                    # (like cd-ing up and back)? (just want behavior to be
                    # consistent w/ other case that makes and then activates
                    # venv)
                fi
            fi
            if confirm "Make (and activate) venv?"; then
                # TODO TODO maybe add prompt to select --system-site-packages
                # flag
                # TODO can i just set a sequence of space separate env vars
                # before command?
                nowarn="0" activate
            fi
        fi
        git init
        # Using this last part rather than $1 in case of trailing slashes
        project="$(basename `pwd`)"
        git remote add origin git@github.com:$GITHUB_USER/$project

        # TODO maybe set origin master thing (if possible before first push) so
        # don't need -u flag on first push

        # This is Github's own automation tool
        if [ -x "$(command -v hub)" ]; then
            # TODO this doesn't seem to avoid need for password on first use.
            # is there a way?
            #export HUB_PROTOCOL="ssh"

            # By default, this makes the repo with the name of the current
            # directory (which we cd'd to above).
            echo "Making public repo on your Github with 'hub'"
            hub create
        fi

        py_file="${project}.py"
        if confirm "Make (and open in vim) $py_file?"; then
            vim $py_file
        fi
    fi
}

# Whether dir is subdir / root of a git repo.
# https://stackoverflow.com/questions/2180270
function is_git_dir() (
    if ! [ -d "$1" ]; then
        #echo "first argument to is_git_dir was not a directory! returning false"
        return 1
    fi
    # since most git commands rely on being inside the git repo. this function
    # is in a subshell (parens) to avoid changing working dir of caller.
    cd "$1"
    git rev-parse --git-dir > /dev/null 2>&1
)

# TODO test!
# Does not seem to return True for something added but not committed, but that's
# OK.
function is_git_tracked() (
    if ! [ -f "$1" ]; then
        #echo "first argument to is_git_tracked was not a file! returning false"
        return 1
    fi
    # since most git commands rely on being inside the git repo. this function
    # is in a subshell (parens) to avoid changing working dir of caller.
    cd $(dirname $1)
    # https://stackoverflow.com/questions/2405305
    git ls-files --error-unmatch "$1" > /dev/null 2>&1
)

# TODO TODO maybe optionally accept a line of files, and then use those instead
# of all files?
# TODO remind myself of + document the purpose of this
function link_to_vagrant() {
    local vagrant_dirs_root=~/src/misc
    if ! [ -d "$vagrant_dirs_root" ]; then
        echo "$vagrant_dirs_root did not exist. clone my misc repo there."
        return 1
    fi

    local lrd="$(lsb_release -d)"
    local vagrant_dir
    local logfile_prefix
    if echo $lrd | grep "18.04" -q; then
        vagrant_dir="${vagrant_dirs_root}/18.04_vagrant"
        logfile_prefix="ubuntu-bionic-18.04"
    elif echo $lrd | grep "16.04" -q; then
        vagrant_dir="${vagrant_dirs_root}/16.04_vagrant"
        # TODO check this one is right
        logfile_prefix="ubuntu-xenial-16.04"
    else
        echo "lsb_release -d did not have either 16.04 or 18.04"
        return 2
    fi

    if ! [ -d "$vagrant_dir" ]; then
        echo "vagrant directory $vagrant_dir did not exist"
        return 3
    fi

    if ! [ -z "${just_cleanup}" ]; then
        printf "destroying vagrant machine (if exists)... "
        vagrant destroy -f > /dev/null 2>&1
        echo "done"

        #if is_git_tracked Vagrantfile; then
        #    echo "Not cleaning up because Vagrantfile tracked by git"
        #    return 1
        #fi

        # Only removing Vagrantfile if it is a symbolic link.
        if [ -L Vagrantfile ]; then
            rm -fv Vagrantfile
        fi
        rm -rfv .vagrant/
        # ex: ubuntu-bionic-18.04-cloudimg-console.log
        rm -fv ${logfile_prefix}-cloudimg-console.log

        return
    fi

    if confirm "copy Vagrantfile instead of linking?"; then
        cp -v $vagrant_dir/Vagrantfile .
    else
        ln -sv $vagrant_dir/Vagrantfile .
    fi

    if confirm "check for box update?"; then
        vagrant box update
    fi

    if confirm "start vagrant and ssh in?"; then
        # This directory seems to contain only nested empty directories
        # when my 18.04 virtualbox VM is down.
        # -quit is to stop at first.
        # TODO is this test command outputting a 0/1? or is my confirm above?
        # i keep seeing it...
        # TODO what is the point of this find command again?
        # fix in copy case (or really, case where vagrant has not yet been run
        # from $vagrant_dir, by using symlinked version, i think / has been
        # destroyed and not run since). outputs this:
        # find: ‘/home/tom/src/misc/18.04_vagrant/.vagrant/’: No such file or
        # directory.
        # 0
        if find ${vagrant_dir}/.vagrant/ -type f -print -quit | wc -l ; then
            # TODO TODO possible to pause for `confirm` y/n prompt to ask
            # whether to `vagrant box update` if the up command (that the one
            # that prints it?) has that out of date warning? e.g.
            # ==> default: A newer version of the box 'ubuntu/bionic64' for
            # provider 'virtualbox' is
            # ==> default: available! You currently have version '20200605.0.0'.
            # The latest is version
            # ==> default: '20200819.0.0'. Run `vagrant box update` to update.
            vagrant up
        fi
        vagrant ssh
    fi

    # seems like the below style of approaches won't work, or will be hard to
    # get to work

    #if ! [ -z "${just_cleanup}" ]; then
    #    # TODO maybe at least warn if args were passed...
    #    echo "deleting *all* symbolic links under $vagrant_dir and exiting"
    #    find $vagrant_dir -type l -delete
    #    return
    #fi

    ##echo "linking to current directory under $vagrant_dir"
    ##ln -rs . ${vagrant_dir}/$(basename `pwd`)

    ## TODO is symlinking everything like this going to present problems?

    #if [ -z "$1" ]; then
    #    # The -r (relative) flag seems necessary for this to work as written.
    #    echo "linking EVERYTHING in current directory under $vagrant_dir"
    #    ln -rs * ${vagrant_dir}/.
    #else
    #    echo "linking files from arguments to $vagrant_dir:"
    #    for f in "$@"
    #    do
    #        echo "$f"
    #        # TODO check $f? abs and don't use -r?
    #        ln -rs $f ${vagrant_dir}/.
    #    done
    #fi

    ## TODO maybe either edit vagrant config or something else so that it cd's
    ## into the symlinked dir upon up/ssh? (just symlinking everything now...)

    #if confirm "cd to vagrant directory and ssh in?"; then
    #    cd ${vagrant_dir}
    #    # This directory seems to contain only nested empty directories
    #    # when my 18.04 virtualbox VM is down.
    #    # -quit is to stop at first.
    #    if find ${vagrant_dir}/.vagrant/ -type f -print -quit | wc -l ; then
    #        vagrant up
    #    fi
    #    vagrant ssh
    #fi
}

# Usage: complete -C "_dir_completion <path-to-complete-from>" <func-to-complete-for>
#
# $1 should be a path that we want subdirectory completions for.
#
# https://stackoverflow.com/questions/56178162
function _dir_completion() {
    # https://www.gnu.org/software/bash/manual/html_node/Programmable-Completion-Builtins.html
    # "$1 is the name of the command whose arguments are being completed, $2 is the word
    # being completed, and $3 is the word preceding the word being completed"
    #
    # (and since the argument we pass via -C takes $1, it shifts all these over one)
    local cmd=$2 cur=$3 pre=$4
    local _cur compreply

    local completion_dir=$1

    _cur="$completion_dir/$cur"
    compreply=( $( compgen -d "$_cur" ) )
    COMPREPLY=( ${compreply[@]#$completion_dir/} )
    if [[ ${#COMPREPLY[@]} -eq 1 ]]; then
        COMPREPLY[0]=${COMPREPLY[0]}
    fi

    # Since -C expects completions printed this way, rather than setting COMPREPLY
    for reply in "${COMPREPLY[@]}"
    do
        printf '%s\n' "$reply"
    done
}

# Usage:
# complete -C "_dir_completion_via_dir_fn <path-to-complete-from>" <func-to-complete-for>
#
# $1 should be a command that prints a path that we want subdirectory completions for.
#
# Use over _dir_completion if you need the path to be computed when the completion is
# requested, rather than when this file is sourced.
function _dir_completion_via_dir_fn() {
    if [ -x "$(command -v $1)" ]; then
        local completion_dir
        if completion_dir=$( $1 2>/dev/null ); then
            _dir_completion ${completion_dir} ${@:2}
        fi
    fi
}


alias cr='cp -r'
alias cpr='cp -r'

# TODO maybe 'git status' if it's a git repo (factor to fn)?
# TODO modify autocompletion to also include stuff under ~/src (assuming it won't be
# shadowed mostly / when we care) and cd there directly (even possible? might need
# completion to add the ~/src/ prefix in those cases)
alias c='cd'
# Uses https://github.com/cykerway/complete-alias installed via my dotfiles setup
complete -F _complete_alias c

function c1() {
    cd "../$1"
}
function c2() {
    cd "../../$1"
}
function c3() {
    cd "../../../$1"
}

# TODO replace this w/ _dir_completion above (-> delete this)
# https://stackoverflow.com/questions/38737675
function _cd_up_n() {
    # https://www.gnu.org/software/bash/manual/html_node/Programmable-Completion-Builtins.html
    # "$1 is the name of the command whose arguments are being completed, $2 is the word
    # being completed, and $3 is the word preceding the word being completed"
    local cmd=$1 cur=$2 pre=$3
    local _cur compreply

    local completion_dir
    if [ "$cmd" = "c1" ]; then
        completion_dir=".."
    elif [ "$cmd" = "c2" ]; then
        completion_dir="../.."
    elif [ "$cmd" = "c3" ]; then
        completion_dir="../../.."
    else
        >&2 echo "command $cmd not supported by completion fn _cd_up_n"
        return 1
    fi

    _cur="$completion_dir/$cur"
    compreply=( $( compgen -d "$_cur" ) )
    COMPREPLY=( ${compreply[@]#$completion_dir/} )
    if [[ ${#COMPREPLY[@]} -eq 1 ]]; then
        COMPREPLY[0]=${COMPREPLY[0]}
    fi
}
# TODO delete if _dir_completion replacements below work (it does not yet)
complete -F _cd_up_n -o nospace -S '/' c1
complete -F _cd_up_n -o nospace -S '/' c2
complete -F _cd_up_n -o nospace -S '/' c3

# not actually working, nor w/ an additional '..' in each. dir seems wrong
# maybe it's partially the extra args?
#complete -C "_dir_completion .." -o plusdirs -o nospace -S '/' c1
#complete -C "_dir_completion ../.." -o plusdirs -o nospace -S '/' c2
#complete -C "_dir_completion ../../.." -o plusdirs -o nospace -S '/' c3

function cs() {
    cd "${HOME}/src/$1"
}
complete -C "_dir_completion ${HOME}/src" -o plusdirs -o nospace -S '/' cs

# TODO maybe add these:
# ti (test import) ~ python -c 'import $1'
# ppv (pv is common i think) (python package version)
#   ~ python -c 'import $1; print($1.__version__)'
#     (check pip first though? or both?)

alias pf="pip freeze"
alias pfg="pip freeze | grep -i"

# TODO TODO add some kind of requirements.txt file to my dotfiles with packages to
# always install fresh in all venvs created through this function. include things like:
# - ipdb
# - darglint / black / etc (unless there is some other way to make the system versions
#   available despite not created an env with --system-site-packages. i forget, did pip
#   installing black for system python3 in 18.04 really make it work in some/all other
#   python3 venvs? or was it another black being used?)
# TODO TODO + add option (probably would want an alias with one additional letter, like
# 'ab' ([b]are) to map to it, to not always require another prompt at startup.)
# TODO TODO TODO recursively search above if none not found echoing which it finds? or
# prompt?
# TODO TODO modify this to print specific python version (and maybe exe path) for the
# python3 it's using, in the "Making virtual env with 'python3 -m venv venv'" line, or
# nearby it
alias a='activate'
alias d="diff_or_deactivate"

function diff_dirs() {
    # TODO refactor to share ignore defs for warn printing and passing via -x
    printf "\033[1;33m" >&2
    printf "Ignoring (if they exist): venv, .git, __pycache__, *.egg-info" >&2
    printf "\033[0m\n" >&2

    diff -q -r -x venv -x .git -x __pycache__ -x *.egg-info "$@"
}
alias diffd='diff_dirs'

if ! [ -x "$(command -v mamba)" ]; then
    export MAMBA_OR_CONDA="conda"
else
    export MAMBA_OR_CONDA="mamba"
fi

alias ca='conda activate'
# TODO TODO implement some kind of cache for list_conda_envs.py, so that it doesn't need
# to take so long for already known environments (with caveat that it would probably
# then sometimes tab complete deleted environment names, but it's not like deleting
# environments is that common...)
#
# Perhaps also see: https://github.com/tartansandal/conda-bash-completion
# (only if useful for other commands. for `conda activate`, this works.)
# Requires my scripts repo to be on path.
complete -o nosort -C list_conda_envs.py ca

#complete -F _complete_alias ca

# [c]onda d[e]activate
alias ce='conda deactivate'
# [c]onda [de]activate
alias cde='conda deactivate'

alias crm="conda env remove --name"
complete -o nosort -C list_conda_envs.py crm

# TODO convert to a fn, so i can take args but still activate after creation
# TODO TODO and at that point, maybe just have 'ca' do both of these things, and if the
# name doesn't already exist, it makes a new one (or at y/n prompts to?)
#
# mamba syntax:
# mamba create -n <name> <list of packages>
#
# [c]onda [m]a[k]e
alias cmk="${MAMBA_OR_CONDA} create -n"

function is_yaml() {
    if [[ ( "$#" != 1 ) ]]; then
        >&2 echo "is_yaml: must pass single filename input"
        return 2
    fi
    # NOTE: not checking we don't have other arguments and not parsing to check it is
    # valid yaml
    if [[ "$1" == *.yml ]] || [[ "$1" == *.yaml ]]; then
        if [ -f "$1" ]; then
            return 0
        else
            >&2 echo "is_yaml: $1 did not exist"
            return 3
        fi
    fi
    return 1
}
# TODO TODO generalize to arbitrary filetypes, defaulting to *.<ext> if only one in cwd
# (though latter behavior may not be what we want in current usage of this)
function single_yaml_arg() {
    local retcode
    local yaml_arg=""
    for x in "$@"
    do
        is_yaml "$x"
        retcode=$?
        case $retcode in
            # 0=true
            0)
                if [ -n "$yaml_arg" ]; then
                    >&2 echo "more than one YAML argument"
                    return 4
                fi;;

            # 1=false
            1) continue;;

            # anything other than 0 or 1 = error
            *) return $retcode;;
        esac

        if [ $retcode -eq 0 ]; then
            yaml_arg="$x"
        fi
    done
    if [ -n "$yaml_arg" ]; then
        echo "$yaml_arg"
    fi
}

function conda_create_from_yaml() {
    # TODO TODO see more recent comments about maybe using "mamba env update"
    # (which does allow a YAML arg) in the mamba case, rather than "mamba create"
    # https://github.com/mamba-org/mamba/issues/633

    # TODO come up w/ mamba replacement for this command (that also uses mamba to
    # download), referencing https://github.com/mamba-org/mamba/issues/633 (even as-is,
    # still faster using mamba, just not as fast as it could be. mamba does solving but
    # not downloading. solving more important anyway.)

    # Excluding the -f flag so we can add it later in the appropriate place
    local create_cmd="${MAMBA_OR_CONDA} env create"

    local yaml_arg
    if ! yaml_arg=$(single_yaml_arg "$@"); then
        return 1
    fi

    if [ -z "$yaml_arg" ]; then
        yaml_arg="environment.yml"
        echo "YAML path not passed. Trying ./environment.yml"
        # So we get the same error message if it doesn't exist.
        if ! is_yaml "$yaml_arg"; then
            return 1
        fi
    fi

    local args_arr=( "$@" )
    if [ -n "$yaml_arg" ]; then
        args_arr=( "${args_arr[@]/$yaml_arg}")
    fi

    local create_cmd_with_args="${create_cmd} -f ${yaml_arg} ${args_arr[*]}"
    eval "${create_cmd_with_args}"
}
# [c]onda (create from) [f]ile
alias cf='conda_create_from_yaml'
# https://unix.stackexchange.com/questions/566390
# Requires extglob to be on (check via `shopt extglob`), but it seems on in (some of) my
# current systems. https://stackoverflow.com/questions/22854848
complete -f -o plusdirs -X '!*.@(yaml|yml)' cf

# TODO parse "name: <name>" line to complete activate command
#alias cfa='conda env create -f && conda activate <TODO>'
alias cls='conda env list'


alias rv="echo 'rm -rf venv' && rm -rf venv"

alias pp="pyp"

# TODO maybe add (aliases->) fn to make a venv w/ arbitrary python version in
# tmp dir?
# [va]grant
alias va="vagrant status"
alias vg="vagrant global-status"
alias vgp="vagrant global-status --prune"
alias vu="vagrant up && vagrant ssh"
alias vr="vagrant reload && vagrant ssh"
alias vh="vagrant halt"
alias vd="vagrant destroy -f"
alias vs="vagrant ssh"
alias vb="vagrant box"
alias vbu="vagrant box update"

# TODO maybe change to va and vd to be kinda consistent w/ how my python venv
# aliases work? (from vl and vc) (would need to remove / change separate vd
# destroy alias above)

# [v]agrant [l]ink (not a real command)
alias vl="echo 'Use alias vc to cleanup Vagrant when done'; link_to_vagrant"
# [v]agrant [c]leanup (not a real command)
alias vc="just_cleanup=0 link_to_vagrant"

# TODO TODO maybe just use "docker attach" anyway...
# https://stackoverflow.com/questions/30960686
#function docker_bash() {
#    # TODO check $1 is valid (running?) image if need be
#    sudo docker exec -it "$1" /bin/bash
#}
#alias dsh="docker_bash"

# TODO TODO change this after figuring out which (if any) commands can be run
# without sudo + after just reconfiguring things to not need to run anything
# with sudo in most circumstance!
#alias docker="sudo docker"

# TODO still pass all extra args through to these though, so i can append -h if i forget
# what they are, etc
# TODO maybe [just] one alias that (re)builds AND then runs?
function docker_build() {
    docker build -t $(basename `pwd`) .
}
# TODO probably dont include "-it" and "bash" by default. two aliases?
function docker_run_bash() {
    # TODO does always specifying '--entrypoint bash' work (if my goal with this
    # command is to always start bash)? (it is necessary if entrypoint is
    # defined as something else in dockerfile, like in my olfactometer)
    #docker run -it $(basename `pwd`) bash
    docker run -it --entrypoint bash $(basename `pwd`)
}
# TODO maybe we actually want this as drmi though? (i.e. are we actually going
# to rm containers more than images?)
function docker_rmi() {
    docker rmi $(basename `pwd`)
}
alias db="docker_build"
alias dr="docker_run_bash"
# TODO maybe change to dbt for [t]est?
# TODO change to just "docker run <x>" by default (without bash entrypoint)?
alias dbr="docker_build && docker_run_bash"
alias drm="docker_rmi"
alias dp="docker system prune"
alias dls="echo 'Images:'; docker image list; echo ''; echo 'Containers:'; docker container list"

alias t="type"
alias w="which"
# (for checking aliases interactively)
alias al="alias"

# prints date as "2026-02-12 12:44:49"
alias now="date '+%F %H:%M:%S'"

# TODO TODO make some command (some tool exist for this?) that prints all
# aliases i have defined (maybe just those in this file) IF they contain
# some substring (e.g. "git"). maybe also want to expand aliases (if that
# wouldn't be default behavior, so that "recursive" aliases still get listed)

# One-line summary of a commit, "<label>: <hash> <date> <subject>". The subject is cut to
# fit the terminal, and ends with " ..." if it was cut or the message has more than it
# (ignoring any final Co-Authored-By lines, which are never shown).
#
# Args:
#   $1: 'always' or 'never', for whether to use color.
#   $2: terminal width to fit the line to, or 0 to never cut the subject.
#   $3: the commit (e.g. HEAD).
#   $4: the label.
#   $5: optional SGR color code (e.g. 31 for red) for the label and subject.
#   $6: optional width to pad "<label>:" to, to align it with other such lines.
function _git_commit_line() {
    local color=$1 cols=$2 rev=$3 label=$4 sgr=$5 width=${6:-0}
    local -a fields=()
    local field
    while IFS= read -r -d '' field; do
        fields+=("$field")
    done < <(git --no-pager log -1 -z --color="$color" \
        --format='%h%x00%C(auto)%h%C(reset)%x00%ad%x00%B' \
        --date=format-local:'%Y-%m-%d %H:%M' "$rev" -- 2>/dev/null)
    [ "${#fields[@]}" -eq 4 ] || return 1
    local hash=${fields[0]} colored_hash=${fields[1]} date=${fields[2]}

    local -a lines
    mapfile -t lines <<< "${fields[3]}"
    # Ignoring trailing blank and Co-Authored-By lines
    local n=${#lines[@]}
    while [ "$n" -gt 0 ] && [[ ${lines[n-1]} =~ ^[[:space:]]*$ || \
            ${lines[n-1],,} == co-authored-by:* ]]; do
        n=$((n - 1))
    done
    # Subject as in git's %s: the first paragraph, with its lines joined by spaces
    local subject= line i=0
    while [ "$i" -lt "$n" ] && [[ ${lines[i]} =~ ^[[:space:]]*$ ]]; do
        i=$((i + 1))
    done
    while [ "$i" -lt "$n" ] && [[ ! ${lines[i]} =~ ^[[:space:]]*$ ]]; do
        line=${lines[i]}
        subject+="${subject:+ }${line%"${line##*[![:space:]]}"}"
        i=$((i + 1))
    done
    # (any line left is followed by a non-blank one, by how n was found)
    local more=0
    if [ "$i" -lt "$n" ]; then
        more=1
    fi

    local padding
    printf -v padding '%*s' $(( width > ${#label} + 1 ? width - ${#label} - 1 : 0 )) ''
    local prefix="$label:$padding $hash $date "
    local room=$(( cols - ${#prefix} ))
    if [ "$cols" -gt 0 ] && [ "${#subject}" -gt "$room" ]; then
        more=1
    fi
    if [ "$more" -eq 1 ]; then
        if [ "$cols" -gt 0 ] && [ $(( ${#subject} + 4 )) -gt "$room" ]; then
            local keep=$(( room - 4 ))
            if [ "$keep" -lt 0 ]; then
                keep=0
            fi
            subject=${subject:0:keep}
        fi
        subject=${subject%"${subject##*[![:space:]]}"}
        subject+="${subject:+ }..."
        # (terminal too narrow for even the '...')
        if [ "$cols" -gt 0 ] && [ "${#subject}" -gt "$room" ]; then
            subject=
        fi
    fi

    local label_color= date_color= reset=
    if [ "$color" = always ]; then
        reset=$'\e[m'
        date_color=$'\e[36m'
        if [ -n "$sgr" ]; then
            label_color=$'\e['"${sgr}m"
        fi
    fi
    local out="$label_color$label:$reset$padding $colored_hash $date_color$date$reset"
    if [ -n "$subject" ]; then
        out+=" $label_color$subject$reset"
    fi
    printf '%s\n' "$out"
}

# The _git_commit_line lines for a remote branch (in red) and HEAD, aligned.
#
# Args:
#   $1, $2: as for _git_commit_line.
#   $3: the remote branch (e.g. @{upstream}).
#   $4: its label (e.g. origin/main).
function _git_remote_and_head_lines() {
    local color=$1 cols=$2 rev=$3 label=$4
    local width=$(( ${#label} > 6 ? ${#label} + 1 : 7 ))
    _git_commit_line "$color" "$cols" "$rev" "$label" 31 "$width"
    _git_commit_line "$color" "$cols" HEAD commit '' "$width"
}

# Returns 0 if fetching from a remote would have ssh prompt for a key's passphrase, as far as
# can be told locally (in a few ms, without connecting): the remote is fetched over ssh,
# there's no shared (ControlMaster) connection open to its host, and of the keys ssh would
# offer, none is in the agent or usable without a passphrase, but one needs a passphrase.
# Otherwise, including when unsure, returns non-zero. (It can't tell which keys the server
# accepts, but ssh only prompts for one the server accepts, after trying the agent's keys.)
#
# Args:
#   $1: the ssh command git runs (e.g. "ssh").
#   $2: the remote.
function _git_ssh_needs_passphrase() {
    local ssh_cmd=$1 url
    url=$(git remote get-url "$2" 2>/dev/null) || return 1
    # ssh://[user@]host[:port]/path (or git+ssh://...), or scp-like [user@]host:path
    local ssh_url_re='^(ssh|git\+ssh|ssh\+git)://([^/@]+@)?([^]/:@[]+)(:([0-9]+))?(/|$)'
    local scp_like_re='^([^/:@]+@)?([^]/:@[]+):'
    local -a dest
    if [[ $url =~ $ssh_url_re ]]; then
        dest=("${BASH_REMATCH[2]}${BASH_REMATCH[3]}")
        if [ -n "${BASH_REMATCH[5]}" ]; then
            dest=(-p "${BASH_REMATCH[5]}" "${dest[@]}")
        fi
    elif [[ $url != *://* && $url =~ $scp_like_re ]]; then
        dest=("${BASH_REMATCH[1]}${BASH_REMATCH[2]}")
    else
        return 1
    fi

    # (running ssh the way git does, so e.g. a -i in core.sshCommand counts)
    local config
    config=$(sh -c "$ssh_cmd -G \"\$@\"" ssh "${dest[@]}" </dev/null 2>/dev/null) || return 1
    if sh -c "$ssh_cmd -O check \"\$@\"" ssh "${dest[@]}" </dev/null >/dev/null 2>&1; then
        return 1
    fi
    local agent_fps key value
    local -a files=()
    # ("<bits> <fingerprint> <comment> (<type>)" per key, or nothing if there's no agent)
    agent_fps=$(ssh-add -E sha256 -l 2>/dev/null)
    while read -r key value; do
        case $key in
            batchmode)
                [ "$value" = yes ] && return 1 ;;
            # (keys from somewhere else)
            pkcs11provider|securitykeyprovider)
                [ "$value" != none ] && [ "$value" != internal ] && return 1 ;;
            identityagent)
                case $value in
                    none) agent_fps= ;;
                    SSH_AUTH_SOCK) ;;
                    *) return 1 ;;
                esac
                ;;
            identityfile)
                [[ $value == *%* ]] && return 1
                files+=("${value/#\~/$HOME}")
                ;;
        esac
    done <<< "$config"

    local file bits fp rest locked=0
    for file in "${files[@]}"; do
        [ -f "$file" ] || continue
        fp=
        read -r bits fp rest < <(ssh-keygen -E sha256 -lf "$file" </dev/null 2>/dev/null)
        if [ -z "$fp" ]; then
            # (can't tell if it's one of the agent's)
            [ -n "$agent_fps" ] && return 1
        elif [[ $agent_fps == *" $fp "* ]]; then
            return 1
        fi
        if ssh-keygen -y -P '' -f "$file" </dev/null >/dev/null 2>&1; then
            return 1
        fi
        locked=1
    done
    [ "$locked" -eq 1 ]
}

# Runs a git fetch, printing the messages on its stderr other than progress (e.g. errors,
# one per line), and returning its exit status. With -s, also shows its progress on one
# line of the terminal (stderr), if it's still going after a second, clearing that once
# done.
#
# Args:
#   -s <label>: show progress, after this label (e.g. "fetching origin: ").
#   $@: the command (e.g. git fetch --progress origin).
function _git_fetch_filtered() {
    local show=0 label= cols=0
    if [ "$1" = -s ]; then
        show=1
        label=$2
        shift 2
        cols=${COLUMNS:-$(tput cols 2>/dev/null || echo 0)}
    fi
    "$@" 2>&1 >/dev/null | perl -e '
        use strict;
        use warnings;
        use IO::Select;
        use Time::HiRes qw(time);
        my ($show, $cols, $label) = @ARGV;
        $| = 1;
        STDERR->autoflush(1);
        my ($buf, $latest, $start, $shown) = ("", undef, undef, 0);
        # e.g. "Receiving objects:  45% (450/1000), 1.20 MiB | 2.40 MiB/s" (updated in
        # place, with \r), "remote: Total 6 (delta 2), ...", and lines ending ", done."
        sub is_progress {
            (my $s = shift) =~ s/^remote: //;
            return $s =~ /^[A-Z][a-z]+( [a-z]+)*: +\d+% \(/ || $s =~ /, done\.$/ ||
                $s =~ /^Total \d+ /;
        }
        # The "From <url>" and (indented) ref update lines, without --quiet
        sub is_summary { return $_[0] =~ /^From / || $_[0] =~ /^ / }
        sub due { return $show && defined $start && time - $start >= 1 }
        sub display {
            my $s = $label . $latest;
            $s = substr($s, 0, $cols - 1) if $cols > 1 && length($s) >= $cols;
            print STDERR "\r\e[K$s";
            $shown = 1;
        }
        # (so Ctrl-C leaves no progress line behind)
        $SIG{INT} = $SIG{TERM} = sub { print STDERR "\r\e[K" if $shown; exit 130 };
        my $sel = IO::Select->new(\*STDIN);
        while (1) {
            # (waiting at most until progress is due to be shown)
            my $wait;
            if ($show && !$shown && defined $start && !due()) {
                $wait = $start + 1 - time;
                $wait = 0 if $wait < 0;
            }
            if ($sel->can_read($wait)) {
                last if !sysread(STDIN, my $chunk, 4096);
                $start //= time;
                $buf .= $chunk;
                while ($buf =~ s/^([^\r\n]*)[\r\n]//) {
                    (my $seg = $1) =~ s/\e\[[0-9;]*[mK]//g;
                    $seg =~ s/\s+$//;
                    next if $seg eq "";
                    if (is_progress($seg)) {
                        $latest = $seg;
                        display() if $shown || due();
                    } elsif (!is_summary($seg)) {
                        print "$seg\n";
                    }
                }
            } elsif (!$shown && defined $latest && due()) {
                display();
            }
        }
        $buf =~ s/\s+$//;
        print "$buf\n" if $buf ne "" && !is_progress($buf) && !is_summary($buf);
        print STDERR "\r\e[K" if $shown;
    ' "$show" "$cols" "$label"
    return "${PIPESTATUS[0]}"
}

# For a remote fetched from GitHub over ssh, fetches a branch anonymously over HTTPS
# instead, if the repo is public, so no SSH key (or its passphrase) is needed. The branch
# goes to its remote-tracking ref, as fetching it from the remote would. If what's there
# is already here (e.g. HEAD), just points that ref at it, without fetching.
#
# Args:
#   $1: the remote.
#   $2: the branch's ref on it (e.g. refs/heads/main).
#   $@ (after those): the fetch command (e.g. git fetch --quiet), to which the URL and
#       refspec are added.
#
# Returns:
#   0 if fetched, 1 (printing why, as git would) if the repo is public but fetching failed
#   (e.g. the branch isn't there), or 2 (printing nothing) if the remote isn't on GitHub,
#   the repo isn't public, or GitHub couldn't be reached quickly.
function _git_public_github_fetch() {
    local remote=$1 ref=$2
    shift 2
    [[ $ref == refs/heads/* ]] || return 2
    local url path
    url=$(git remote get-url "$remote" 2>/dev/null) || return 2
    local ssh_re='^(ssh://([^/@]+@)?github\.com(:22)?/|([^/:@]+@)?github\.com:)'
    ssh_re+='([^/]+/[^/]+)$'
    [[ $url =~ $ssh_re ]] || return 2
    path=${BASH_REMATCH[5]%/}
    path=${path%.git}
    # (only with the default refspec, so the remote-tracking ref is the usual one)
    git config --get-all "remote.$remote.fetch" | \
        grep -qxF "+refs/heads/*:refs/remotes/$remote/*" || return 2
    local dst=refs/remotes/$remote/${ref#refs/heads/}
    local https=https://github.com/$path.git

    # (-c credential.helper= and no prompts, so a private repo fails, rather than being
    # fetched with whatever credentials are around)
    local -a anon_git=(env GIT_TERMINAL_PROMPT=0 GIT_ASKPASS= SSH_ASKPASS=
        git -c credential.helper=)
    local out rc tip
    out=$(timeout 5 "${anon_git[@]}" ls-remote --exit-code "$https" "$ref" 2>/dev/null)
    rc=$?
    if [ "$rc" -eq 2 ]; then
        echo "couldn't find remote ref $ref"
        return 1
    elif [ "$rc" -ne 0 ]; then
        return 2
    fi
    tip=$(awk -v ref="$ref" '$2 == ref { print $1; exit }' <<< "$out")
    [ -n "$tip" ] || return 2
    # (not just checking the commit is here, as a killed fetch can leave it, without the
    # rest of what it was fetching)
    if [ -n "$(git for-each-ref --contains "$tip" 2>/dev/null)" ]; then
        if [ "$(git rev-parse --verify --quiet "$dst")" != "$tip" ]; then
            git update-ref -m "fetch: from $https" "$dst" "$tip" || return 2
        fi
        return 0
    fi
    local err
    # ($1 is the command, e.g. _git_fetch_filtered, and the rest its args)
    err=$("$@" "$https" "+$ref:$dst")
    rc=$?
    [ "$rc" -eq 0 ] && return 0
    err=${err%%$'\n'*}
    echo "${err#fatal: }"
    return 1
}

# Fetches from a remote quietly, without waiting long on a remote that isn't reachable,
# and (unless -p) never prompting. On failure, prints why (the first line of git's error,
# or that it timed out, and if so whether the ref has commits there not yet fetched) and
# returns non-zero.
#
# Args:
#   -p: for when someone is at the terminal. If the fetch would need credentials (e.g. an
#       SSH key with a passphrase, not yet in the agent), and the remote isn't a public
#       GitHub repo (which is fetched over HTTPS instead, without them, with or without
#       -p; see _git_public_github_fetch), fetches letting ssh / git prompt for them. That's decided up front for ssh keys where _git_ssh_needs_passphrase can
#       tell, and otherwise by the quick fetch failing for want of them. (With
#       `AddKeysToAgent yes` in ~/.ssh/config, ssh then adds the key to the agent, so a
#       push right after doesn't prompt again.) If instead the fetch times out, with
#       commits left to fetch, asks whether to keep fetching. Either fetch after that has
#       no time limit. Any fetch still going after a second shows its progress.
#   $1: the remote.
#   $2: optional ref on it (e.g. refs/heads/main), to fetch only that.
function _git_quick_fetch() {
    local prompt=0
    if [ "$1" = -p ]; then
        prompt=1
        shift
    fi
    local remote=$1 ref=$2
    local ssh_cmd=${GIT_SSH_COMMAND:-$(git config core.sshCommand)}
    ssh_cmd=${ssh_cmd:-ssh}
    local -a no_prompt_env=(GIT_TERMINAL_PROMPT=0 GIT_ASKPASS=
        GIT_SSH_COMMAND="$ssh_cmd -o ConnectTimeout=5 -o BatchMode=yes")
    # (submodules' commits aren't needed for the status, and failing to fetch them would
    # fail the fetch)
    local -a show=() fetch=(git fetch --no-recurse-submodules)
    if [ "$prompt" -eq 1 ] && [ -t 2 ]; then
        show=(-s "fetching $remote: ")
        # (fetch.unpackLimit=1 so the objects received go to index-pack, which shows its
        # progress when told to, rather than (if fewer than 100, e.g. a few large files)
        # unpack-objects, which only does so when its stderr is a terminal)
        fetch=(git -c fetch.unpackLimit=1 fetch --no-recurse-submodules --progress)
    else
        fetch+=(--quiet)
    fi

    local err rc slow=0 creds=0
    if [ "$prompt" -eq 1 ] && _git_ssh_needs_passphrase "$ssh_cmd" "$remote"; then
        creds=1
    else
        err=$(_git_fetch_filtered "${show[@]}" \
            env "${no_prompt_env[@]}" timeout 10 "${fetch[@]}" "$@")
        rc=$?
        if [ "$rc" -eq 124 ]; then
            # The ref's commit on the remote, if not yet fetched (so probably what was
            # taking long), or nothing if it was something else (e.g. a slow network).
            # (Not just checking if the commit is here, as a killed fetch can leave it,
            # without the rest of what it was fetching.)
            local tip=
            if [ -n "$ref" ]; then
                tip=$(env "${no_prompt_env[@]}" timeout 4 git ls-remote "$remote" "$ref" \
                    2>/dev/null | awk -v ref="$ref" '$2 == ref { print $1; exit }')
                if [ -n "$tip" ] && [ -n "$(git for-each-ref --contains "$tip" \
                        "refs/remotes/$remote/" 2>/dev/null)" ]; then
                    tip=
                fi
            fi
            if [ -z "$tip" ]; then
                echo "timed out"
                return 1
            fi
            local branch=${ref#refs/heads/}
            # (to stderr, as stdout is the failure message)
            local question="$remote's $branch has new commits (up to ${tip:0:7}), but"
            question+=" fetching them timed out. keep fetching?"
            if [ "$prompt" -eq 1 ] && _git_confirm "$question" >&2; then
                slow=1
            else
                echo "timed out; its $branch is now at ${tip:0:7}, not fetched yet"
                return 1
            fi
        # (ssh's "Permission denied (publickey).", or git's "could not read Username for
        # '<url>': terminal prompts disabled")
        elif [ "$rc" -ne 0 ] && \
            [[ $err == *'Permission denied ('* || $err == *'terminal prompts disabled'* ]]
        then
            creds=1
        fi
    fi
    if [ "$creds" -eq 1 ]; then
        # (a public GitHub repo is fetched over HTTPS instead, without the credentials. Not
        # under `timeout` with -p, where there are no prompts to wait on, so a large fetch
        # can finish.)
        local -a anon_fetch=(env GIT_TERMINAL_PROMPT=0 GIT_ASKPASS= SSH_ASKPASS=)
        [ "$prompt" -eq 0 ] && anon_fetch+=(timeout 10)
        anon_fetch+=(git -c credential.helper= "${fetch[@]:1}")
        local anon_err
        anon_err=$(_git_public_github_fetch "$remote" "$ref" \
            _git_fetch_filtered "${show[@]}" "${anon_fetch[@]}")
        case $? in
            0) return 0 ;;
            1) echo "$anon_err"; return 1 ;;
        esac
        if [ "$prompt" -eq 1 ]; then
            slow=1
        fi
    fi
    if [ "$slow" -eq 1 ]; then
        # (not under `timeout`, which runs commands in a process group that can't read the
        # terminal)
        err=$(_git_fetch_filtered "${show[@]}" \
            env GIT_SSH_COMMAND="$ssh_cmd -o ConnectTimeout=5" "${fetch[@]}" "$@")
        rc=$?
    fi
    if [ "$rc" -eq 0 ]; then
        return 0
    fi
    err=${err%%$'\n'*}
    echo "${err#fatal: }"
    return 1
}

function _git_n_commits() {
    if [ "$1" -eq 1 ]; then
        echo "1 commit"
    else
        echo "$1 commits"
    fi
}

# Prints the prompt "$1 [y/N] ", and reads a single key (without needing enter). Returns 0
# if it was y or Y.
function _git_confirm() {
    local reply rest
    printf '%s [y/N] ' "$1"
    # Read without echo, then discarding the rest of multi-character keys (e.g. arrows), so
    # neither shows up as garbage.
    read -r -s -n 1 reply
    read -r -s -t 0.05 -n 64 rest
    if [[ $reply == [[:print:]] ]]; then
        printf '%s' "$reply"
    fi
    echo
    [ "$reply" = y ] || [ "$reply" = Y ]
}

# Prints the remote `git push` would push a branch without an upstream to: its pushRemote,
# remote.pushDefault or branch.<name>.remote if set, otherwise the only remote if there's
# just one, or else origin. Returns non-zero (printing nothing) if that remote doesn't exist.
#
# Args:
#   $1: the branch's ref (e.g. refs/heads/main).
function _git_push_remote() {
    local -a remotes
    mapfile -t remotes < <(git remote)
    local remote r
    remote=$(git for-each-ref --format='%(push:remotename)' "$1")
    if [ -z "$remote" ]; then
        if [ "${#remotes[@]}" -eq 1 ]; then
            remote=${remotes[0]}
        else
            remote=origin
        fi
    fi
    for r in "${remotes[@]}"; do
        if [ "$r" = "$remote" ]; then
            echo "$remote"
            return 0
        fi
    done
    return 1
}

# How HEAD compares to a remote branch, as git_status_compact's header puts it (e.g.
# "ahead of origin/main by 2 commits").
#
# Args:
#   $1: the remote branch's name to show (e.g. origin/main).
#   $2: the remote branch (e.g. @{upstream}).
#   $3, $4: how many commits HEAD is ahead of / behind it.
function _git_compared_to() {
    local name=$1 rev=$2 ahead=$3 behind=$4
    if [ "$ahead" -eq 0 ] && [ "$behind" -eq 0 ]; then
        echo "up to date with $name"
    elif [ "$behind" -eq 0 ]; then
        echo "ahead of $name by $(_git_n_commits "$ahead")"
    elif [ "$ahead" -eq 0 ]; then
        echo "behind $name by $(_git_n_commits "$behind")"
    # (e.g. after one side's history was rewritten, as by git filter-repo)
    elif ! git merge-base HEAD "$rev" >/dev/null 2>&1; then
        echo "no commits in common with $name"
    else
        echo "diverged from $name ($ahead ahead, $behind behind)"
    fi
}

# Stops `git status` listing files as modified when their only changes are ones a clean
# filter drops (e.g. the model / effort defaults in this repo's claude_settings.json).
# If such a change alters the file's size, git calls the file modified without running the
# filter, until the size recorded in the index is updated. This does that, with `git add`,
# for each file with a filter attribute whose filtered contents (and mode) match the index,
# which stages nothing.
function _git_refresh_filtered() {
    local top meta path old_mode new_mode old_oid filter
    top=$(git rev-parse --show-toplevel 2>/dev/null) || return 0
    while IFS= read -r -d '' meta && IFS= read -r -d '' path; do
        read -r old_mode new_mode old_oid _ <<< "$meta"
        if [ "$old_mode" != ":$new_mode" ] || [ ! -f "$top/$path" ]; then
            continue
        fi
        filter=$(git -C "$top" check-attr filter -- "$path")
        case ${filter##*: } in
            unspecified|unset) continue ;;
        esac
        if [ "$(git -C "$top" hash-object --path "$path" -- "$path" 2>/dev/null)" = \
                "$old_oid" ]; then
            git -C "$top" add -- "$path"
        fi
    done < <(git -C "$top" diff-files --raw --no-abbrev -z 2>/dev/null)
}

# `git status`, but first fetching the current branch's upstream (so the comparison with it
# is current), and with git's "On branch X" and "Your branch is ..." lines (and the blank
# line after them) replaced by:
#   branch: X, <up to date with / ahead of / behind / diverged from> <upstream> [...]
#   <upstream>: <hash> <date> <subject>   (only if upstream has commits HEAD doesn't)
#   commit:     <hash> <date> <subject>   (for HEAD)
# git has no config for that part of the long format (it's hardcoded in wt-status.c), so
# this post-processes git's output.
#
# If the branch has no upstream, it's instead compared to the branch of the same name on
# the remote `git push` would push to (see _git_push_remote), fetching that, as in:
#   branch: X, no upstream; ahead of origin/X by 2 commits
# or, if the remote has no such branch:
#   branch: X, no upstream; not on origin
#
# If that fetch needs credentials (e.g. an SSH key with a passphrase, not yet in the agent),
# a public GitHub repo is fetched over HTTPS instead, without them. Otherwise, if run
# interactively, ssh / git prompt for them. If it times out with commits left to fetch,
# this asks whether to keep fetching (see _git_quick_fetch -p).
# Without an upstream, this then offers to set that remote branch as upstream (going on to
# the offers below if so), or if the remote has no such branch, to push the branch to it
# and set that as upstream (as `git push -u` does).
# If the branch is behind its upstream, this offers to pull, with --autostash (so with or
# without unstaged changes) and, while pull.ff is "only" (so a plain pull would refuse to if
# the branch is also ahead), --rebase. With staged changes, it instead warns that pulling
# would unstage them (as --autostash doesn't keep what was staged apart), and doesn't offer.
# If instead it is ahead of its upstream (and not also behind), and `git push` would push
# to that upstream branch, this offers to push just this branch to it (with or without
# uncommitted changes, which pushing doesn't touch).
function git_status_compact() {
    local color=never cols=0
    if [ -t 1 ]; then
        cols=${COLUMNS:-$(tput cols 2>/dev/null || echo 0)}
        if [ "$(git config --get-colorbool color.status true)" = true ]; then
            color=always
        fi
    fi
    local yellow= green= reset= nl=$'\n'
    if [ "$color" = always ]; then
        yellow=$'\e[33m'
        reset=$'\e[m'
        # (a softer green, where the terminal supports 256 colors)
        if [ "$(tput colors 2>/dev/null || echo 0)" -ge 256 ]; then
            green=$'\e[38;5;114m'
        else
            green=$'\e[32m'
        fi
    fi

    local interactive=0
    if [ -t 0 ] && [ -t 1 ]; then
        interactive=1
    fi

    local header= commit_lines= ref ahead=0 behind=0 pushes_to_upstream=0
    # (for a branch without an upstream, see below)
    local new_remote= new_upstream= not_on_remote=0
    # (fails if HEAD is detached, leaving git's "HEAD detached at X" line as is)
    if ref=$(git symbolic-ref --quiet HEAD 2>/dev/null); then
        local branch=${ref#refs/heads/}
        local head_oid remote merge_ref
        # (no output if the branch has no commits yet)
        read -r head_oid remote merge_ref < <(git for-each-ref \
            --format='%(objectname) %(upstream:remotename) %(upstream:remoteref)' "$ref")

        local fetch_note= fetch_err
        local -a fetch_opts=()
        if [ "$interactive" -eq 1 ]; then
            fetch_opts=(-p)
        fi
        if [ -n "$remote" ] && [ "$remote" != . ] && ! fetch_err=$(
                _git_quick_fetch "${fetch_opts[@]}" "$remote" "$merge_ref"); then
            fetch_note="couldn't fetch $remote: $fetch_err"
        fi

        local upstream upstream_ref push_ref track
        local format='%(upstream:short)%1f%(upstream)%1f%(push)%1f'
        format+='%(upstream:track,nobracket)'
        IFS=$'\x1f' read -r upstream upstream_ref push_ref track < <(
            git for-each-ref --format="$format" "$ref")
        [[ $track =~ ahead\ ([0-9]+) ]] && ahead=${BASH_REMATCH[1]}
        [[ $track =~ behind\ ([0-9]+) ]] && behind=${BASH_REMATCH[1]}
        # (%(push) is empty e.g. with push.default=simple and a differently named upstream,
        # and is some other ref e.g. with a pushRemote, where pushing would be to elsewhere)
        if [ -n "$push_ref" ] && [ "$push_ref" = "$upstream_ref" ]; then
            pushes_to_upstream=1
        fi

        # Without an upstream, the remote branch to offer as one, or (if the remote has no
        # branch of this name) the remote to offer to push to
        if [ -n "$head_oid" ] && [ -z "$upstream" ] && new_remote=$(_git_push_remote "$ref")
        then
            if ! fetch_err=$(_git_quick_fetch "${fetch_opts[@]}" "$new_remote" "$ref"); then
                if [[ $fetch_err == "couldn't find remote ref "* ]]; then
                    not_on_remote=1
                else
                    fetch_note="couldn't fetch $new_remote: $fetch_err"
                fi
            fi
            # (if the fetch failed otherwise, comparing to what was last fetched, if any)
            if [ "$not_on_remote" -eq 0 ] && git rev-parse --verify --quiet \
                    "refs/remotes/$new_remote/$branch" >/dev/null; then
                new_upstream=$new_remote/$branch
                read -r ahead behind < <(git rev-list --left-right --count \
                    "HEAD...refs/remotes/$new_upstream")
            fi
        fi

        header="branch: $branch"
        local in_sync=0 compared_rev= compared_name=
        if [ -z "$head_oid" ]; then
            :
        elif [ -n "$new_upstream" ]; then
            compared_rev=refs/remotes/$new_upstream
            compared_name=$new_upstream
            header+=", no upstream; $(_git_compared_to "$compared_name" "$compared_rev" \
                "$ahead" "$behind")"
        elif [ "$not_on_remote" -eq 1 ]; then
            header+=", no upstream; not on $new_remote"
        elif [ -z "$upstream" ]; then
            header+=", no upstream"
        elif [ "$track" = gone ]; then
            header+=", upstream $upstream is gone"
        else
            compared_rev='@{upstream}'
            compared_name=$upstream
            header+=", $(_git_compared_to "$compared_name" "$compared_rev" "$ahead" \
                "$behind")"
            if [ "$ahead" -eq 0 ] && [ "$behind" -eq 0 ]; then
                in_sync=1
            fi
        fi
        # Green if HEAD is known to match upstream, otherwise (incl. if the fetch failed) yellow
        if [ "$in_sync" -eq 1 ] && [ -z "$fetch_note" ]; then
            header="$green$header$reset"
        else
            header="$yellow$header$reset"
        fi
        if [ -n "$fetch_note" ]; then
            header+="$nl$yellow($fetch_note)$reset"
        fi
        if [ "$behind" -gt 0 ]; then
            commit_lines=$(_git_remote_and_head_lines "$color" "$cols" "$compared_rev" \
                "$compared_name")
        fi
    fi
    if [ -z "$commit_lines" ]; then
        commit_lines=$(_git_commit_line "$color" "$cols" HEAD commit)
    fi
    if [ -n "$commit_lines" ]; then
        header+="${header:+$nl}$commit_lines"
    fi

    _git_refresh_filtered
    # (header passed via the environment, since awk -v would interpret any backslashes)
    git -c color.status="$color" status --no-ahead-behind "$@" | \
        GIT_STATUS_HEADER=$header GIT_STATUS_CLEAN_COLOR=$green awk '
        BEGIN {
            headers = "^(Changes to be committed|Changes not staged for commit|" \
                "Unmerged paths|Untracked files|Ignored files):$"
            final_lines = "^(no changes added to commit|" \
                "nothing added to commit but untracked files present)"
            tracked_changes = "^(Changes to be committed|Changes not staged for commit|" \
                "Unmerged paths):$"
        }
        function plain(s) { gsub(/\033\[[0-9;]*m/, "", s); return s }
        NR == 1 {
            # Replacing "On branch X", but keeping e.g. "HEAD detached at X"
            if (plain($0) !~ /^On branch /) print
            if (ENVIRON["GIT_STATUS_HEADER"] != "") print ENVIRON["GIT_STATUS_HEADER"]
            next
        }
        # Drops the "Your branch ..." lines (and any hints after them), through the blank
        # line ending them. Only an initial commit has a blank line right after line 1.
        NR == 2 && plain($0) ~ /^Your branch / { skip = 1; next }
        NR == 2 && plain($0) == "" { next }
        skip { if (plain($0) == "") skip = 0; next }
        # Changes to tracked files (exit status 3 at the end)
        plain($0) ~ tracked_changes { tracked_changed = 1 }
        # Lowercasing section headers (SGR color codes have no uppercase letters)
        plain($0) ~ headers {
            match($0, /[A-Z]/)
            $0 = substr($0, 1, RSTART - 1) tolower(substr($0, RSTART, 1)) \
                substr($0, RSTART + 1)
        }
        ENVIRON["GIT_STATUS_CLEAN_COLOR"] != "" && \
                plain($0) ~ /^nothing to commit, working tree clean/ {
            $0 = ENVIRON["GIT_STATUS_CLEAN_COLOR"] plain($0) "\033[m"
        }
        # Drops the final blank line + "no changes added to commit" or "nothing added to
        # commit but untracked files present"
        held_blank && plain($0) ~ final_lines { held_blank = 0; next }
        held_blank { print held; held_blank = 0 }
        plain($0) == "" { held = $0; held_blank = 1; next }
        { print }
        END {
            if (held_blank) print held
            if (tracked_changed) exit 3
        }
    '
    local -a codes=("${PIPESTATUS[@]}")

    if [ "$interactive" -eq 0 ]; then
        return "${codes[0]}"
    fi
    if [ "$not_on_remote" -eq 1 ]; then
        if _git_confirm "push to $new_remote/$branch, and set that as upstream?"; then
            git_push_compact -u "$new_remote" "$ref:$ref"
            return
        fi
        return "${codes[0]}"
    elif [ -n "$new_upstream" ]; then
        if ! _git_confirm "set upstream to $new_upstream?"; then
            return "${codes[0]}"
        fi
        git branch --set-upstream-to="refs/remotes/$new_upstream" || return
        upstream=$new_upstream
        remote=$new_remote
        merge_ref=$ref
        push_ref=$(git for-each-ref --format='%(push)' "$ref")
        if [ "$push_ref" = "refs/remotes/$new_upstream" ]; then
            pushes_to_upstream=1
        fi
    fi
    if [ "$behind" -gt 0 ]; then
        if ! git diff --cached --quiet 2>/dev/null; then
            echo "${yellow}not offering to pull: --autostash would unstage the staged" \
                "changes (commit or unstage them first)$reset" >&2
            return "${codes[0]}"
        fi
        local -a pull_opts=(--autostash)
        local how=
        if [ "$(git config pull.ff)" = only ]; then
            pull_opts+=(--rebase)
            [ "$ahead" -gt 0 ] && how=", rebasing $(_git_n_commits "$ahead") onto them"
        fi
        if [ "${codes[1]}" -ne 0 ]; then
            how+=", stashing changes meanwhile"
        fi
        if _git_confirm "pull $(_git_n_commits "$behind") from $upstream$how?"; then
            git pull "${pull_opts[@]}"
            return
        fi
    elif [ "$ahead" -gt 0 ] && [ "$behind" -eq 0 ] && [ "$pushes_to_upstream" -eq 1 ]; then
        # (an explicit refspec, so e.g. push.default=matching doesn't also push other
        # branches)
        if _git_confirm "push $(_git_n_commits "$ahead") to $upstream?"; then
            git_push_compact "$remote" "$ref:$merge_ref"
            return
        fi
    fi
    return "${codes[0]}"
}

function git_fn() {
    if [ "$#" -eq 0 ]; then
        git_status_compact
    else
        git "$@"
    fi
}

# TODO TODO alias mv to some function that first tries git mv, then mv if not
# in a git repo (same with rm?) (or prompt if it detects the argument(s) of
# either are in git control?)
alias gmv='git mv'
complete -F _complete_alias gmv

alias grm='git rm'
complete -F _complete_alias grm

alias g='git_fn'

# Gives `g` all of git's completion (subcommands, git aliases, options, refs, ...), via
# the helper git's completion script provides for this. That script is otherwise only
# loaded on first `git <TAB>`.
# (bash-completion isn't loaded in non-interactive shells, e.g. Claude Code's)
# _comp_load replaces the deprecated _completion_loader in bash-completion>=2.12
if declare -F _comp_load >/dev/null; then
    _comp_load git
elif declare -F _completion_loader >/dev/null; then
    _completion_loader git
fi
if declare -F __git_complete >/dev/null; then
    __git_complete g git
fi

# TODO git init before both of these adds? init idempotent, or need to check?
alias ga='git add'
complete -F _complete_alias ga

#  https://stackoverflow.com/questions/572549/difference-between-git-add-a-and-git-add
# "stages modifications and deletions, without new files"
# (generally what i would want)
alias gau='git add -u'
complete -F _complete_alias gau

alias gaa='git add --all'
complete -F _complete_alias gaa

#alias gac='git commit -am'
alias gac='git_commit_add'

alias gca='git commit --amend'
complete -F _complete_alias gca

# Where the lists `gc` uses (for completion, and to pick SSH or HTTPS) are kept: `repos`
# has a line <owner>/<repo> for each GitHub repo I have access to, and `owners` a line for
# my account and for each organization I'm in.
_GITHUB_REPO_CACHE_DIR="${XDG_CACHE_HOME:-$HOME/.cache}/github_repos"

# Rewrites those lists, from the GitHub API via `gh` (takes a few seconds). Does nothing if
# another refresh is already running.
function github_repo_cache_refresh() {
    if ! command -v gh >/dev/null; then
        echo "github_repo_cache_refresh: needs gh (and 'gh auth login')" >&2
        return 1
    fi
    local dir=$_GITHUB_REPO_CACHE_DIR
    mkdir -p "$dir" || return
    (
        flock -n 9 || exit 0
        gh api --paginate 'user/repos?per_page=100' --jq '.[].full_name' \
            > "$dir/repos.tmp" && mv "$dir/repos.tmp" "$dir/repos" || exit
        {
            gh api user --jq .login &&
                gh api --paginate 'user/orgs?per_page=100' --jq '.[].login'
        } > "$dir/owners.tmp" && mv "$dir/owners.tmp" "$dir/owners"
    ) 9> "$dir/lock"
}

# Prints the URL to clone a GitHub repo from, never with a trailing .git: over SSH if it's
# under my account or one of my organizations (or is otherwise a repo I have access to),
# else over HTTPS.
#
# Args:
#   $1: <owner>/<repo>, <repo> (under the first of MY_GITHUB_ACCOUNTS the cached list
#       has it under, else $GITHUB_USER), or any GitHub URL for the repo (or for a page
#       within it)
#
# Returns 1 (printing nothing) if $1 is none of those, or is an existing path.
function _github_clone_url() {
    local spec=$1 owner repo
    local url_re='^(https?://|git://|ssh://)?([^/@]+@)?(www\.)?github\.com[:/]+([^/]+)/([^/?#]+)'
    local short_re='^([A-Za-z0-9][A-Za-z0-9-]*)/([A-Za-z0-9._-]+)/?$'
    local bare_re='^[A-Za-z0-9._-]+$'
    if [[ $spec =~ $url_re ]]; then
        owner=${BASH_REMATCH[4]}
        repo=${BASH_REMATCH[5]}
    elif [ ! -e "$spec" ] && [[ $spec =~ $short_re ]]; then
        owner=${BASH_REMATCH[1]}
        repo=${BASH_REMATCH[2]}
    elif [ ! -e "$spec" ] && [ -n "$GITHUB_USER" ] && [[ $spec =~ $bare_re ]]; then
        owner=$GITHUB_USER
        repo=$spec
        local account
        for account in "${MY_GITHUB_ACCOUNTS[@]}"; do
            if grep -qixF -- "$account/$repo" "$_GITHUB_REPO_CACHE_DIR/repos" 2>/dev/null
            then
                owner=$account
                break
            fi
        done
    else
        return 1
    fi
    repo=${repo%.git}

    local dir=$_GITHUB_REPO_CACHE_DIR
    # (GitHub's names are case-insensitive)
    if printf '%s\n' "${MY_GITHUB_ACCOUNTS[@]}" | grep -qixF -- "$owner" ||
        grep -qixF -- "$owner" "$dir/owners" 2>/dev/null ||
        grep -qixF -- "$owner/$repo" "$dir/repos" 2>/dev/null; then
        echo "git@github.com:$owner/$repo"
    else
        echo "https://github.com/$owner/$repo"
    fi
}

# `git clone`, but the repository can also be given as <owner>/<repo> on GitHub, as just
# <repo> for one under my account (or one of MY_GITHUB_ACCOUNTS), or as any GitHub URL for it, which are cloned from the URL _github_clone_url gives. Anything else
# (other URLs, local paths, git clone's options, the directory to clone into) is passed on
# as is.
function github_clone() {
    if [ "$#" -eq 0 ]; then
        echo "usage: github_clone <owner>/<repo>|<repo>|<url> [<dir>] [<git clone options>]" >&2
        return 2
    fi
    local -a args=()
    local arg url skip=0 found=0
    for arg in "$@"; do
        if [ "$skip" -eq 1 ]; then
            skip=0
        elif [ "$found" -eq 0 ]; then
            case $arg in
                # (options whose value is the next argument)
                -b|-o|-u|-c|-j|--branch|--origin|--upload-pack|--config|--jobs|--depth|\
                --reference|--reference-if-able|--template|--separate-git-dir|--filter|\
                --shallow-since|--shallow-exclude|--revision|--bundle-uri|--server-option)
                    skip=1
                    ;;
                -*)
                    ;;
                *)
                    if url=$(_github_clone_url "$arg"); then
                        arg=$url
                    fi
                    found=1
                    ;;
            esac
        fi
        args+=("$arg")
    done
    git clone "${args[@]}"
}

# Inside a git repo, `git commit -m`. Anywhere else, github_clone.
function git_commit_or_clone() {
    if git rev-parse --is-inside-work-tree >/dev/null 2>&1; then
        git commit -m "$@"
    else
        github_clone "$@"
    fi
}

# Completes github_clone's repository argument from the cached list of repos I have access
# to: first the owner (alongside the bare names of repos under $GITHUB_USER), if what's
# typed so far matches several of those, then <owner>/<repo>. The
# list is fetched on first use, and refreshed in the background (for the next completion)
# once over an hour old.
function _github_clone_complete() {
    COMPREPLY=()
    local cur=${COMP_WORDS[COMP_CWORD]} i
    if [[ $cur == -* ]]; then
        return
    fi
    for ((i = 1; i < COMP_CWORD; i++)); do
        if [[ ${COMP_WORDS[i]} != -* ]]; then
            return
        fi
    done

    local repos=$_GITHUB_REPO_CACHE_DIR/repos
    if [ ! -s "$repos" ]; then
        github_repo_cache_refresh 2>/dev/null
    elif [ -n "$(find "$repos" -mmin +60 2>/dev/null)" ]; then
        (github_repo_cache_refresh &) >/dev/null 2>&1
    fi
    if [ ! -r "$repos" ]; then
        return
    fi

    local -a matches owners mine
    mapfile -t matches < <(compgen -W "$(<"$repos")" -- "$cur")
    if [[ $cur != */* ]]; then
        if [ "${#matches[@]}" -gt 0 ]; then
            mapfile -t owners < <(printf '%s\n' "${matches[@]%%/*}" | sort -u)
        fi
        if [ -n "$GITHUB_USER" ]; then
            mapfile -t mine < <(compgen -W "$(sed -n "s|^$GITHUB_USER/||Ip" "$repos")" \
                -- "$cur")
        fi
        if [ $((${#owners[@]} + ${#mine[@]})) -gt 1 ]; then
            COMPREPLY=("${owners[@]/%/\/}" "${mine[@]}")
            compopt -o nospace
            return
        elif [ "${#mine[@]}" -eq 1 ]; then
            COMPREPLY=("${mine[@]}")
            return
        fi
    fi
    COMPREPLY=("${matches[@]}")
}

# As _github_clone_complete, but only outside of a git repo.
function _git_commit_or_clone_complete() {
    COMPREPLY=()
    if ! git rev-parse --is-inside-work-tree >/dev/null 2>&1; then
        _github_clone_complete
    fi
}

# TODO TODO change to work w/ multiple -m flags (or decide how else i want to write
# commit messages to use new lines, or otherwise format them better than i'm doing now)
# https://stackoverflow.com/questions/5064563
alias gc='git_commit_or_clone'
complete -o bashdefault -o default -F _git_commit_or_clone_complete gc

# TODO TODO either here or somewhere else, which maybe gets called here,
# have wrap git push, so that if it fails b/c there are remote changes,
# prompt to automatically rebase and retry + prompt to open github
# in web browser (+improve message on diffs? or is it already OK?)
# (not really intending to actually do both, but rather just want the
# convenience of using gp for both pushing and pulling)
# (if i get this working, can add back gpr and maybe remove gu* stuff)
#alias gp='git pull && git push --follow-tags'

# Using this for just git push until I can fix the above and get confidence in it.
# TODO what was --follow-tags for again?
# For git_push_compact, after a rejected push: if the remote branch the current branch
# pushes to has commits HEAD doesn't (after fetching it), prints the _git_commit_line lines
# for it and HEAD.
#
# Args:
#   $1, $2: as for _git_commit_line.
function _git_push_rejected_summary() {
    local color=$1 cols=$2 ref
    ref=$(git symbolic-ref --quiet HEAD) || return 0
    local push push_short remote remote_ref upstream upstream_ref
    local format='%(push)%1f%(push:short)%1f%(push:remotename)%1f%(push:remoteref)%1f'
    format+='%(upstream)%1f%(upstream:remoteref)'
    IFS=$'\x1f' read -r push push_short remote remote_ref upstream upstream_ref < <(
        git for-each-ref --format="$format" "$ref")
    if [ -z "$push" ] || [ "$remote" = . ]; then
        return 0
    fi
    # (push:remoteref is empty with push.default=simple, where the push branch is upstream)
    if [ -z "$remote_ref" ] && [ "$push" = "$upstream" ]; then
        remote_ref=$upstream_ref
    fi
    local fetch_err
    if ! fetch_err=$(_git_quick_fetch "$remote" ${remote_ref:+"$remote_ref"}); then
        local yellow= reset=
        if [ "$color" = always ]; then
            yellow=$'\e[33m'
            reset=$'\e[m'
        fi
        echo "$yellow(couldn't fetch $remote: $fetch_err)$reset"
    fi
    if [ -n "$(git rev-list -1 "HEAD..$push" -- 2>/dev/null)" ]; then
        _git_remote_and_head_lines "$color" "$cols" "$push" "$push_short"
    fi
}

# `git push`, but with the "To <remote>" line lowercased, and (if the push is rejected
# because the remote has commits HEAD doesn't) followed by the same remote / HEAD commit
# lines `g` shows. Only git's stderr goes through the filter, which passes progress updates
# through as they come.
function git_push_compact() {
    local color=never cols=0
    local -a git_opts=() push_opts=()
    if [ -t 2 ]; then
        cols=${COLUMNS:-$(tput cols 2>/dev/null || echo 0)}
        if [ "$(git config --get-colorbool color.push true)" = true ]; then
            color=always
            git_opts=(-c color.push=always -c color.remote=always)
        fi
        # (git only shows progress by default when stderr is a terminal)
        local arg quiet=0
        for arg in "$@"; do
            case $arg in
                -q|--quiet) quiet=1 ;;
            esac
        done
        if [ "$quiet" -eq 0 ]; then
            push_opts=(--progress)
        fi
    fi

    local -a codes
    {
        git "${git_opts[@]}" push "${push_opts[@]}" "$@" 2>&1 1>&3 3>&- | perl -e '
            $| = 1;
            my ($buf, $rejected) = ("", 0);
            # Each line (or progress update, ending in \r) as soon as it is complete
            while (sysread(STDIN, my $chunk, 4096)) {
                $buf .= $chunk;
                while ($buf =~ s/^([^\r\n]*[\r\n])//) {
                    my $line = $1;
                    (my $plain = $line) =~ s/\e\[[0-9;]*m//g;
                    $rejected = 1 if $plain =~ /^ ! \[rejected\]/;
                    $line =~ s/^To /to /;
                    print $line;
                }
            }
            print $buf;
            exit($rejected ? 3 : 0);
        ' >&2 3>&-
        codes=("${PIPESTATUS[@]}")
    } 3>&1
    if [ "${codes[1]}" -eq 3 ]; then
        _git_push_rejected_summary "$color" "$cols" >&2
    fi
    return "${codes[0]}"
}

# Completes `gp ...` as `git push ...`. (__git_complete can't do this, as git's completion
# for push arguments checks that the command word is "push".)
function _complete_gp() {
    declare -F __git_wrap__git_main >/dev/null || return 0
    local cmd=${COMP_WORDS[0]}
    local pre=${COMP_LINE%%"$cmd"*}
    COMP_WORDS=(git push "${COMP_WORDS[@]:1}")
    COMP_CWORD=$((COMP_CWORD + 1))
    COMP_LINE="${pre}git push${COMP_LINE#"$pre$cmd"}"
    COMP_POINT=$((COMP_POINT + 8 - ${#cmd}))
    __git_wrap__git_main
}

alias gp='git_push_compact'
complete -o bashdefault -o default -o nospace -F _complete_gp gp

# TODO make function gcp that passes all input ***WITHOUT MANGLING ANYTHING VIA SHELL
# INTERFERENCE*** (test!) to `git commit -m <here>` and then pushes as well
# (may more or less be equivalent to fixing my old commit fn)

# git [u]pdate (not a real command, just mnemonic)
# (and gp is already taken, and u is second letter of p[u]ll)
# might return this to without --rebase if other types of git pull end up being major
# parts of my workflow
#alias gu='git pull'
alias gu='git pull --rebase'
complete -F _complete_alias gu

alias gur='git pull --rebase'
complete -F _complete_alias gur
# delete if there's push command starting with r i want to use?
alias gpr='git pull --rebase'
complete -F _complete_alias gpr

# TODO would need some way to find default branch name of remote (e.g. main or master?).
# new github CLI have anything useful here?
# [g]it [u]pdate [u]pstream
#alias guu='git fetch upstream && git rebase upstream/main'

alias grc='git rebase --continue'
alias gra='git rebase --abort'

# NOTE: not using 'gs' because the ghostscript package provides gs under the same name.
# Doesn't seem to be installed by default on 18.04.5 (from *.manifest file), but:
# tom@blackbox:~$ aptitude why ghostscript
# i   ghostscript-x Depends ghostscript (= 9.26~dfsg+0-0ubuntu0.18.04.14)
# tom@blackbox:~$ aptitude why ghostscript-x
# i   ubuntu-unity-desktop Depends ghostscript-x

# "[g]it [s]tash" ([a]dd)
alias gsa='git stash'
complete -F _complete_alias gsa
# "[g]it [st]ash"
alias gst='git stash'
complete -F _complete_alias gst

# TODO as long as `gs`=ghostscript isn't installed, alias to gs too?
# TODO or just do it? is shadowing builtin stuff generally safe (i.e. are changes only
# in "interactive" terminals or something)?

# --date=short seems to just be the YYYY-MM-DD iso w/o time info, which is what I want.
alias gsl='git stash list --date=short'
complete -F _complete_alias gsl
# NOTE: this will not drop if the stash has a conflict.
# TODO may want to also echo a warning to drop after resolving conflict, assuming exit
# code reflects whether there was one. exit code was 1 in one test where there were
# conflicts, so this might work
alias gsp="git stash pop || printf \"\e[1;33m\nYou must manually 'git stash drop' after resolving conflict\n\e[0m\""
alias gsd='git stash drop'
complete -F _complete_alias gsd

# TODO maybe use whatever shell pointer to a text editor there is, rather than
# hardcoding 'vi'?
alias gi='vi .gitignore'

alias gl='git log'
complete -F _complete_alias gl
alias glf='git log --follow'
complete -F _complete_alias glf
# TODO just glp?
alias glfp='git log --follow --patch'
complete -F _complete_alias glfp
# [g]it [l]og [h]ead (just show the first entry)
alias glh='git log -1'
complete -F _complete_alias glh

# TODO have this output git diff HEAD if argument is already added (though maybe with a
# message also printed to notify that this is happening)
alias gd='git diff'
# TODO modify this completion to only apply to files changed ('git diff' completion
# doesn't do this either, at least as i have it installed)
complete -F _complete_alias gd

alias gds='git diff --staged'
complete -F _complete_alias gds

alias gdh='git diff HEAD'
alias gdh1='git diff HEAD~1'
complete -F _complete_alias gdh gdh1

alias gls='git ls-files'
complete -F _complete_alias gls

# TODO delete. this doesn't make it as easy to see when an entire directory is
# untracked, since it will show a line for each file in all subdirectories (so output is
# also more verbose than i want). does NOT print ignored files w/ --exclude-standard
# --exclude-standard:
# "Add the standard Git exclusions: .git/info/exclude, .gitignore in each directory, and
#  the user’s global exclusion file."
#alias glsu='git ls-files --others --exclude-standard'
# `git status -u --ignored` (u to include untracked files) was also overly verbose
#

# TODO add version that also totals up size of all (space savings if deleted)?
# maybe sorting each line by size too?
# TODO modify this to strip off the 'Would remove ' prefix from the dry run? will every
# line always start with that (make python script wrapper that asserts it?)?
# TODO any circumstances where we actually need the -f? one quick check didn't seem to
# indicate so, but leaving shouldn't hurt, as long as -n (dry-run) stays there
#
# https://stackoverflow.com/questions/3801321
# x=include ignored files, n=dry-run, f=force (needed?), d=recursve
alias glsu='git clean -dxnf'
complete -F _complete_alias glsu

# TODO other approaches?
#
# https://stackoverflow.com/questions/23350139
# NOTE: "This approach is only able to register content being added to a file, though,
# not content being removed from the file"
function last-modified() {
    git blame -p "$1" | awk '
        BEGIN {
            print 0;
        }
        $1 == "author-time" {
            print $2;
        }' | sort -n | tail -n 1
}

function list-files() {
    for file in $(git ls-files); do
        # TODO TODO format date better. currently lines look like:
        # 1740012133 file.pdf
        # (may need todo in last-modified above, but also change how sorting is done
        # there / below alongside)
        echo "$(last-modified $file) $file"
    done
}
alias glsr='list-files | sort -n'

alias grv='git remote -v'

alias grs='git remote set-url'
complete -F _complete_alias grs
# TODO though make a function / script to just automatically switch it to my account,
# cause that's what i'm using this for... and i currently still have to type the
# git@github.com:tom-f-oconnell/ part
alias grso='git remote set-url origin'
alias grau='git remote add upstream'

# TODO maybe just use hub here? it have something like this?
# TODO how to deal w/ origin + upstream? just pick origin?
# (probably prompt and have then enter a number selecting which / both)
# Prints https URL of a remote's web page.
# Args (both optional): <remote> (default "origin"), <url-suffix> (default "#readme")
function print_repo_url() {

    local remote
    # Assuming if $1 is empty $2 must also be. ...maaaybe not true?
    if [ -z "$1" ]; then
        remote="origin"
    else
        remote="$1"
    fi

    local url_suffix
    if [ -z "$2" ]; then
        url_suffix=""
        # TODO delete (make a new alias that passes this first? no longer want this by
        # default)
        #url_suffix="#readme"
    else
        url_suffix="$2"
    fi

    # TODO TODO check some lines contain remote before proceeding. fail w/ msg.
    #
    # TODO break out below so `git remote -v` is separate or otherwise figure out how
    # to make this fail gracefully w/ reminder about what it does if used not in a git
    # repo (as part of pipe, ext code seems to be 0 regardless of failure in first
    # step? though there is still stderr output)
    #
    # Getting https link, no matter auth in 'git remote -v'
    echo "$(git remote -v | grep "$remote" | change_git_auth.py h)${url_suffix}"
}

# Same args as print_repo_url, but also opens the URL in the default browser.
function open_repo_in_browser() {
    local url
    url="$(print_repo_url "$@")"

    local browser="$(xdg-settings get default-web-browser)"
    echo "opening $url in $browser"
    xdg-open "$url"
}

# TODO just go to my own gh page if not in a git repo?
# TODO TODO update open_repo_in_browser to make a new window (so as to not often need to
# switch to the last-used firefox window in another workspace)
# TODO TODO update print_repo_url/open_repo_in_browser to also take a path in repo, and
# link to the code there in github when passed
alias gw='print_repo_url origin'
alias gwo='open_repo_in_browser origin'
alias gwu='print_repo_url upstream'

# /commits seems to use default branch, which is what I want.
alias gwl='print_repo_url origin /commits'
alias gwul='print_repo_url upstream /commits'

alias gb='git branch'
complete -F _complete_alias gb

# Requires grip, installable via `sudo apt install grip` (movein.sh does). `pip install
# grip`, as on 20.04, no longer works outside a venv.
function render_and_display_markdown() {

    # TODO better to use mktemp or something?
    local grip_export_path='/tmp/grip_render.html'

    # TODO modify to take argument or default to opening lone *.md file if there is one
    local markdown_path='README.md'

    # TODO try to use vim w/ the iamcco/markdown-preview.nvim plugin i'm using to
    # replace need to install this separate thing? `vim <x>.md +MarkdownPreview` almost
    # does what i want, but i would ideally want this to happen in the background in a
    # way where both vim and whatever is serving the rendered HTML exit after closing
    # the preview
    # TODO why does my version of grip not seem to work like `grip --export` example in
    # README (only working w/ `--export` if i explicitly specify markdown file like
    # `grip README.md --export`)
    # TODO any way to get these renders to show up in a dark theme like i have
    # configured on github? same question but for my vim plugin too.

    rm -f "$grip_export_path"
    # TODO add grip arg to put [relative/full?] path to file in title, so unambiguous if
    # looking at multiple
    grip "$markdown_path" --export "$grip_export_path" --quiet && xdg-open "$grip_export_path"
}
# [m]ark[d]own
alias md='render_and_display_markdown'

# TODO add 'rg' alias to remove git repo if:
# - no uncommitted changes / untracked files
# - git push is already dne / repo is behind (perhaps also try it?)
# - there are no files in the repo that are not in the repo (e.g. ignored files that
#   don't show up as untracked in status output). maybe just prompt to delete them (one
#   prompt to delete all)?

# TODO make alias to vagrant up + vagrant ssh (and just ssh if already up)
# + one for tearing it down

# TODO TODO replace MY_GITHUB_ACCOUNTS / `clone` w/ something `hub` offers, if
# applicable

function clone_with_auth_retry() {
    # $1 JUST the <account>/<repo> part of the URL
    # $2 (optional) path to clone the repo
    if [ -z "$1" ]; then
        echo "clone_with_auth_retry missing first argument!"
        return 2
    fi
    # A note on git+Github's behavior: https auth will succeed without requiring
    # a username and password for public repos, while SSH will fail for public
    # repos (it seems. i used vagrant to test and maybe i just didn't specify
    # ssh key password correctly, and then it got saved?)

    # TODO if SSH fails and HTTPS works, maybe set some global (to parent shell)
    # visible env var to indicate which auth to use (so that future calls to
    # this fn, from same shell, don't need to try ssh?)

    # TODO (on reboot, because my ssh agent is usually running as my config
    # is now) test what the exit code / output is if SSH key password is just
    # entered incorrectly. we may not want to treat that as below.

    account="$(awk -F/ '{print $1}' <<< $1)"
    if [ -z "$account" ]; then
        echo "Do not start first argument of clone_with_auth_retry with /"
        return 4
    fi

    if [ -z "$2" ]; then
        # could also check this is non-empty / valid
        dir="$(awk -F/ '{print $2}' <<< $1)"
    else
        dir="$2"
    fi
    # Checking this b/c git still gives exit code 128 in this case it seems.
    if [ -e "$dir" ]; then
        # technically it wouldn't fail if it was an empty dir, but whatever
        echo "clone would fail because ./$dir already exists!"
        return 5
    fi

    url="https://github.com/$account"
    # Assuming that account will exist if in this array.
    # https://stackoverflow.com/questions/3685970
    if [[ ! " ${MY_GITHUB_ACCOUNTS[@]} " =~ " $account " ]]; then
        # https://stackoverflow.com/questions/38806153
        if curl -s --head  --request GET ${url} | grep "404 Not Found" > /dev/null
        then
            echo "Github account at: $url did not exist!"
            return 3
        fi
    fi

    # TODO find some nice way to also capture stderr? this doesn't work.
    #out="$(git clone git@github.com:$1 $2 2>&1)" # (just has stdout i think)
    # see: https://stackoverflow.com/questions/13806626

    # git exit code is 128 in both the case when cloning a (public, in test)
    # repo ssh fails AND the case where the repo does not exist
    local out="$(git clone git@github.com:$1 $2)"
    #out="$(git clone git@github.com:$1 $2 2>/dev/null)"
    #out="$(stderr_too 'git clone git@github.com:'$1' '$2)"
    c1_exit_code="$?"
    #echo "c1: $c1_exit_code"

    # TODO could refactor a bit using a fn that implements checking logic
    # below and takes full url

    if [ "$c1_exit_code" -eq 0 ]; then
        # TODO any way to do this, while preserving both stderr and stdout?
        # (printing to correct streams)
        printf "$out"

    elif [ "$c1_exit_code" -eq 128 ]; then
        #echo "git clone with ssh auth failed. retrying with https..."
        # originally wanted to fallback to https, but i found it annoying
        # that it hangs (prompting for password) if repository doesn't exist
        # (b/c it could be private, presumably)
        # TODO maybe still fallback to https somehow, as long as we can not hang
        #git clone https://github.com/$1 $2

        #echo "git clone with ssh auth failed. retrying with no auth..."
        local out="$(git clone git://github.com/$1 $2)"
        #out="$(git clone git://github.com/$1 $2 2>/dev/null)"
        #out="$(stderr_too 'git clone git://github.com/'$1' '$2)"
        c2_exit_code="$?"
        if [ "$c2_exit_code" -eq 0 ]; then
            printf "$out"
            return

        elif [ "$c2_exit_code" -eq 128 ]; then
            #echo "git clone with no auth failed"
            #echo "c2: $c2_exit_code"
            return $c2_exit_code

        else
            printf "$out"
            echo "unexpected exit code ($c2_exit_code) from git clone."
            return $c2_exit_code
        fi

    else
        printf "$out"
        echo "unexpected exit code ($c1_exit_code) from git clone. aborting."
        return $c1_exit_code
    fi
}

# TODO TODO accept full url and handle that
# (so i can just copy paste url from github w/o having to edit it, negating
# convenience)
function clone() {
    # $1 <account>/<repo> or <repo> if under MY_GITHUB_ACCOUNTS
    # $2 (optional) path to clone the repo

    n_slashes=$(grep -F -c '/' <<< "$1")
    if [ -z "$1" ]; then
        # TODO maybe move to usage message (accessible how?) and just
        # fail w/ a simpler message like below?
        printf "First argument must be <account>/<repo> or, if under one of "
        printf "MY_GITHUB_ACCOUNTS, <repo> also works\n\nMY_GITHUB_ACCOUNTS:\n"
        printf '%s\n' "${MY_GITHUB_ACCOUNTS[@]}"
        return 1

    elif [ "$n_slashes" -eq 2 ]; then
        # TODO maybe add more descriptive usage message here
        echo "Too many arguments (expected 1-2)"
        return 1

    elif [ "$n_slashes" -eq 1 ]; then
        repo_url="$1"
        clone_with_auth_retry $1 $2

    elif [ "$n_slashes" -eq 0 ]; then
        for account in "${MY_GITHUB_ACCOUNTS[@]}"
        do
            # TODO print counter (like (1/2))?
            echo "Trying account: $account"
            clone_with_auth_retry $account/$1 $2
            ec="$?"
            if [ "$ec" -eq 0 ]; then
                return
            # The code I return if directory already existed.
            elif [ "$ec" -eq 5 ]; then
                return $ec
            fi
        done
    fi
}

# TODO option to exclude stuff not modified past a certain date / recency?
# TODO test these (at least mgf) can also show if upstream has stuff we don't
# TODO TODO have it print output in order of when anything in each repo was last
# modified (or reverse)?
# TODO TODO modify/wrap mgitstatus so i can have an option to show git status for
# (certain?) flagged stuff
# TODO add another alias that runs this, but only on repos modified within some
# reasonable time window (maybe ~1week / ~1mo)
#
# I believe the first command is *just* to warn about non-git directories, which is why
# it is fine that the mgf alias below only passes the -f argument to the second command.
#
# Need to follow the install instructions for this in my dotfiles README
# repo
alias _mg='mgitstatus -w --no-push --no-pull --no-upstream --no-uncommitted --no-untracked --no-stashes -e -d 1; mgitstatus -e -d 1'
alias mg='echo "not fetching each repo (mgf to fetch each too)"; _mg'

# TODO TODO should i have an option without all the --no-* flags above? want to check
# some of those things too sometimes?

# Also do a fetch on each repo (can be slower)
alias mgf='_mg -f'


function reload_bashrc() {
    # Might still want to do this, in cause sourcing screws with other
    # parts of the venv / conda env...
    #if in_virtual_env; then
    #    echo "Some virtual environment active. Deactivate and recall."
    #    return 1
    #fi
    echo "reloading ~/.bashrc"
    # Because virtual envs fuck with PS1, though at least some other
    # parts still seem to work after sourcing ~/.bashrc
    curr_ps1=$PS1
    source ~/.bashrc
    PS1=$curr_ps1
}

# TODO maybe define this / related to deactivate / reactivate any virtual envs
# (or more easily, just warn and NOOP if one is active) first, so that ps1
# / other env stuff is preserved
#alias sb="echo 'reloading ~/.bashrc'; source ~/.bashrc"
# TODO maybe 'set +o xtrace' before (to disable) and restore whatever value we had for
# xtrace after?
alias sb="reload_bashrc"

alias o="sudo"

alias rb="sudo reboot"

alias wow='wine /media/tb/Games/wow-4.3.4/wow_434.exe 1>/dev/null 2>/dev/null &'

alias lmms='$HOME/src/lmms/build/lmms'
alias lac='LAC'

#alias plots='scp tom@eftm.duckdns.org:~/lab/hong/src/*html .'
alias fiji='$HOME/Fiji.app/ImageJ-linux64'
alias ImageJ='$HOME/Fiji.app/ImageJ-linux64'

alias f='cd ~/shared/FoundryVTT'

# TODO get vim formatting (e.g. gq) to work with bash comments (recomment new
# lines) + string handling + command breaking


function wake_host() {
    # NOTE: input not actually used now cause iface and mac are hardcoded for
    # nas... (since i couldn't figure out how to look them up when the computer
    # was off)
    host_to_wake="$1"
    if ! host "$host_to_wake" > /dev/null 2>&1; then
        echo "host does not exist"
        return 1
    fi

    # TODO shouldn't there be some way to query pfsense for the mac address
    # (the DHCP server that has the static mapping...), rather than relying on
    # the ARP cache?

    # iface and host_mac can be retrieved by "arp -an <hostname / ip>"
    # if this computer talked to that host recently
    # This file should have these two fields on the same line, whitespace
    # separated.
    iface_and_hostmac=`cat ~/.nas_iface_and_hostmac`
    iface=$(echo $iface_and_hostmac | awk '{print $1}')
    hostmac=$(echo $iface_and_hostmac | awk '{print $2}')

    #echo "iface: $iface"
    #echo "hostmac: $hostmac"

    sudo etherwake -i $iface $hostmac
}
alias wakenas='wake_host nas'

alias s='ssh'
alias sx='ssh -Y'
alias sshx='ssh -Y'

alias sa='ssh atlas'
alias sax='ssh -Y atlas'
alias shx='ssh -Y hal'

alias scpr='scp -r'

alias tm='tmux'
# TODO some shortcut for attaching to the most recent (anything like this already built
# in to tmux?)? (like w/ no args)
# TODO TODO convenience wrapper to open a terminal, ssh, and tmux attach to each session
# in tmux list-sessions output?
# TODO also have this cd to the dir first (also in tls output), to have tab of terminal
# reflect (at least initial) path correctly
alias ta='tmux attach -t'
# among my scripts repo. runs `tmux list-sessions` (with it's own -F option), and also
# checks for files open in child editor processes, and appends that info to end of each
# session line
# TODO another version that only lists those with directories sharing prefix w/ current
# dir?
alias tls='list_files_being_edited_under_tmux_sessions.py'

# Just obfuscating a bit, in case somebody is scraping Github for SSH aliases...
# There's probably a better way.
duck_pfx="eftm."
shsp1=12
shsp2=48
alias bb="ssh tom@${duck_pfx}duckdns.org -p ${shsp1}${shsp2}"
alias bbx="ssh tom@${duck_pfx}duckdns.org -p ${shsp1}${shsp2} -X"

# TODO what was this for again? forcing use of password? but why?
alias snk='ssh -o PubkeyAuthentication=no'
#alias atty='stty -F /dev/ttyACM0 cs8 9600 ignbrk -brkint -icrnl -imaxbel -opost
#-onlcr -isig -icanon -iexten -echo -echoe -echok -echoctl -echoke noflsh -ixon
#-crtscts -hupcl'

function xdg_open_with_default() {
    if [ ! -z $1 ]; then
        # (have arguments)
        xdg-open "$@"
    else
        # (have no arguments, open current directory in GUI file browser)
        xdg-open .
    fi
}
alias x='xdg_open_with_default'

alias rs='rsync -auvP'
complete -F _complete_alias rs

alias cpconf='cp $HOME/catkin/src/multi_tracker/examples/sample_data/config_20160412_134708_N1.py .; mv config_20160412_134708_N1.py config_`ls -p | grep bag | sed s/_delta_video.bag//g`.py'


# TODO actually re-setup my windows ~/.bash[rc/_aliases], so it works for git
# bash (in addition to still working for WSL)

# Trying to detect Git Bash on Windows, to alias python so it works on
# my Windows 10 setup, using the Python 3.8 that I think I installed from
# the Windows store?
if [[ "$(uname)" =~ ^MINGW.*  ]]; then
    # A crude empirical test to distinguish Git Bash from the MINGW that came
    # with MSYS2, Windows 10 5/24/2020
    if printenv | grep -i git | grep -i path -q; then
        # https://stackoverflow.com/questions/32597209
        alias python='winpty python'
        alias python3='winpty python3'
    fi
fi

# TODO might want to test some other way if the RHS of either could be something
# other than empty or an executable file (what -x tests for) (for example, an
# alias)
# TODO TODO check all other uses of command across my dotfiles don't make the
# same mistake
if [ -x "$(command -v python3)" ]; then
    if ! [ -x "$(command -v python)" ]; then
        alias python='python3'
    fi
fi
alias py='python'
complete -F _complete_alias py

alias pyw='python -W error'
complete -F _complete_alias pyw

alias py3='python3'
alias p='python'
alias p3='python3'
alias p3m='python3 -m'
# TODO also print full python version number
# TODO also print real path if any symlinks
alias wp='printf "\`which python\`="; which python'
alias wp3='which python3'

function which_module() {
    # TODO tab completion w/ installed modules
    # TODO NOOP/err if no non-empty arg passed (or >1)
    # TODO check module is importable / suitable err if not
    # TODO TODO deal w/ cases like:
    # AttributeError: module 'hong2p' has no attribute '__file__'
    # (caused by editable? encountered calling from natural_odors venv)
    local pyfile=`python -c "import $1; print($1.__file__)"`
    echo "__file__: $pyfile"
    # TODO skip everything below if above failed

    # TODO test behavior if there is a symlink somewhere in path +
    # probably indicate if there is a symlink (also printing target)

    # TODO TODO print whether managed by pip (conda too?) (and version)
    # + install url? possible?
    # (w/ ssh, pip freeze in conda seems to include hash... https in regular
    # venv seems not to)

    # TODO TODO instead some command that searches using full path, rather than
    # module name?
    echo "\`pip freeze\` entry: $(pip freeze | grep -i $1)"

    # TODO TODO only do conda list after testing a (non-base?) conda env is
    # active (expected list to be empty in regular venv, but it's not)

    # https://stackoverflow.com/questions/16391208
    # TODO test w/ [editable/not] folders
    echo "last modified: $(date -r $pyfile)"

    # maybe just if not implementing symlink checking...
    # https://stackoverflow.com/questions/545387
    # TODO suppress final '  -'
    #echo "$(find $pyfile -type f -print0)"
    # TODO TODO test in case where pyfile is a file, rather than a directory.
    # (e.g. w/ `which_module chemutils` from natural_odors venv)
    echo "hash: $(find $pyfile -type f -print0 | sort -z | xargs -0 sha1sum | sha1sum)"
}
alias wm='which_module'

# TODO TODO TODO pip alias that first makes a backup of conda environment (in some
# central directory), any time pip is used in an active conda environment, to actually
# be able to rollback stuff if pip screws something up

alias pi='pip install'

alias pie='pip install -e'
# TODO just always do this one, if adding [dev] doesn't fail if not present, or maybe
# detect if there is an extras_require={... ,'dev'=..., ...} key, and call this if so
# TODO TODO TODO modify this to take a path and append '[dev]' to the end of it
alias pied='pip install -e .[dev]'
complete -d pie

function pig() {
    if ! [ "$#" -eq 1 ]; then
        echo "must have one argument in form of <Github-user>/<repo>"
        return 1
    fi

    # TODO TODO check if it's in a hardcoded list w/ repos i have ssh set up for or
    # explicitly test that somehow (then using ssh://github.com:<user>/<repo>),
    # defaulting to https auth str?
    # TODO or just like pig[s/h] for the one i'll use less?

    pip install "git+https://github.com/$1"
}

function pir() {
    if [ "$#" -eq 0 ]; then
        pip install -r requirements.txt
    else
        pip install -r "$@"
    fi
}
complete -f -o plusdirs -X '!*.txt' pir

# TODO TODO change this to a function that uninstalls python package(s) defined
# in setup.py in current directory if no argument is specified.
# (and maybe make another alias that combines this with subsequently
# reinstalling, via 'pip install .'?). could probably shortcut to just
# uninstalling the name of the current directory / directory name of git repo
# root. (pr is a builtin tool related to printing text files, but probably still
# fine to use that for this alias...)
# Only this one seems to need confirmation (and thus -y), for some reason.
# TODO custom tab completion (pip uninstall doesn't seem to have it either, at least by
# default)
alias pu='pip uninstall -y'
# TODO similar completion for an upgrade alias, if i can think of what a good alias for
# that would be...
complete -o nosort -C list_pip_installed.py pu

alias pup='pip install --upgrade pip'

# Invoking a Python script this way will avoid BdqQuit traceback on Ctrl+D at an
# `ipdb.set_trace()` breakpoint https://stackoverflow.com/questions/34914704
# NOTE: pretty sure this wasn't working correctly (some prints leading up to breakpoint
# weren't there. maybe it was breaking at start of script and i just needed to continue
# or something?)
#alias pd='python -m ipdb'

# https://stackoverflow.com/questions/39162569
alias pt='pytest --pdbcls=IPython.terminal.debugger:Pdb'

# requires a 'slow' mark is defined in project pytest config, as well as using the mark
# where appropriate on specific tests
alias pytestfast='pt -m "not slow"'
alias ptfast='pytestfast'
alias ptf='pytestfast'

# TODO TODO implement completion for running single tests by name, so that if you type
# pytest test/test_util.py::<TAB> it lists/completes through functions defined in that
# file w/ test prefix
# TODO TODO just make all the aliases treat a single argument (at least in single
# quotes?) as a substring to use the `-k 'pattern'` to match w/

# The --capture=no allows debug breakpoints in code to work, and the --pdb starts one
# (postmortem only?) after test fails. Former might interfere w/ some pytest functions?
# TODO separate alias including the postmortem?
#alias pytestdebug='pt --capture=no --pdb'
alias pytestdebug='pt --capture=no'
alias ptdebug='pytestdebug'
alias ptd='pytestdebug'

alias ptfd='pt -m "not slow" --capture=no'
alias ptdf='pt -m "not slow" --capture=no'

# [p]y[t]est [p]ostmortem
alias ptp='pt --capture=no --pdb'

# Show durations for all tests (n>0 shows for n slowest)
alias pytesttime='pt --durations=0'
alias pttime='pytesttime'

# TODO make something that wraps this (+ copies a template requirements and stuff that
# i like, makes an environment, installs them, etc) (maybe also structures stuff like i
# might want for GH-pages stuff, w/ docsrc and docs)
alias sq='sphinx-quickstart'
# TODO also check '_build'? it seems that is the default, and only after changing the
# Makefile created by sphinx-quickstart (or changing some parameter as part of
# quickstart?) was one of mine named just 'build'.
# "sphinx test" (sb "build" was taken by source bash)
alias st='make html && xdg-open build/html/index.html'

# TODO also alias mf3 to a version of that that forces python3
# (maybe have former intead just always default to python3 if available though?)
#alias mf="python -c 'import '"

# TODO TODO maybe make something to count frequency of commands you use and make
# like a huffman kind of tree from it (to assign shorter codes, maybe also
# weight by keys in resting position, w/ weights falling off further away?
# someone have a model for the ergonomic impact of each key?)

# Trying this out for a bit:
# TODO TODO wrap w/ a fn or something can can check if we have recently called
# update, to avoid need for u?
alias u='sudo apt update'
alias i='sudo apt install -y'
alias r='sudo apt remove -y'
alias saa='sudo apt autoremove'

if [ -x "$(command -v ipython3)" ]; then
    if ! [ -x "$(command -v ipython)" ]; then
        alias ipy='ipython3'
        alias ipython='ipython3'
    else
        alias ipy='ipython'
    fi
fi
alias ipy3='ipython3'

alias j='jupyter notebook'

function open_csv_as_pandas_dataframe() {
    ipython -i -c "import pandas as pd; fname=\"$1\"; df = pd.read_csv(fname); print(f'\n{fname}\n\n{df}')"
}
alias pd='open_csv_as_pandas_dataframe'
complete -f -o plusdirs -X '!*.csv' pd

# TODO also:
# - grep for '@profile' or the like (ideally uncommented...) (would need to move to fn)
#   and don't call (but warn) if missing
# - install line_profiler if missing?
# - delete output file?
alias prof='kernprof -l -v -u 1'

# `pip install memory-profiler`. Uses same @profile decorator as kernprof above.
alias memprof='python -m memory_profiler'

# TODO wrapper to get the biggest offenders / remove many consecutive non-run lines?
# TODO maybe an alias to [prompt and] remove each '@profile' / similar that exists in
# python files in current tree?

alias cm='cd ~/catkin && catkin_make'

# if this ever causes problems with logs, can also include ROS_LOG_DIR=/home/user/.ros/log
# TODO move this alias to hong-lab-system dependent deployment file,
# likely as w/ some env vars
#alias roslaunch='ROS_HOME=`pwd` roslaunch'
# TODO why does tab completion not seem to work with this one? can i make it?
alias rl='ROS_HOME=`pwd` roslaunch'

# TODO had alias e=exit on blackbox, and c=clear, and i might prefer those
#alias e='cd $EXP_DIR'
#alias cdc='cd ~/src/al_imaging'
# d=data
#alias cdd='cd /media/threeA/Tom/flies/'
# & cdd that uses env var to go to data

# TODO rename to rd?
alias fd='roscd'

# TODO TODO TODO replace this check of completion_loader w/ something that
# works for functions (what _completion_loader is here, as you can see w/
# "type _completion_loader" on blackbox (which has it defined))
# ('type' might work. try to use a test as shell indep as possible.)

# TODO TODO related to above, maybe make my own function that tests if something
# is either an executable OR an alias that points to one? not sure yet whether
# i want to include anything else, like bash functions...

#if [ -x "$(command -v _completion_loader)" ]; then
#    # TODO idk why this worked in one terminal, but now seems to have issues in
#    # new ones...  see where .bash_aliases is sourced in whatever sources
#    # completion stuff i suppose
#
#    # TODO _completion_loader isn't a ROS thing, though, right?
#    # should i also be testing for ROS presence first?
#    _completion_loader roscd
#
#    # got from `complete -p roscd`
#    complete -o nospace -F _roscomplete_sub_dir fd
#fi

# TODO change this into a function so it can work for whichever arduino version
# we actually have installed in my home directory
# (and that doesn't risk opening multiple like it does with asterisk)
alias arduino='~/arduino-*/arduino'

# Library Update
# TODO maybe find whichever arduino is actually installed?
alias lu='cd $HOME/arduino-1.8.3/libraries rm -rf ros_lib && rosrun rosserial_arduino make_libraries.py .'

# TODO refactor / rename this. maybe break mt_aliases into another file so they can be installed
# and this can be generated from them?
alias mt_aliases='printf "e - cd to experiment directory (set with \$EXP_DIR)\np - play back delta video\nt - standard tracking pipeline\nf - detect rois and launch a tracking pipeline for each\nu - launch rectified usb_cam node (camera must have been calibrated)\nd - makes a directory named as the date, and populates it with template configuration files\nc - launch unrectified pointgrey camera\n"'

# might need sudo on pgrep?
# sudo xargs or xargs sudo?
alias labpython='pgrep python -u lab | sudo xargs kill'
alias tompython='(pgrep python -u tom | sudo xargs kill); (pgrep record -u tom | sudo xargs kill)'

# TODO could use same set of env vars i was planning on using for analysis
# TODO how-to on setting up this kind of key -> lab github
alias transfer_data='rsync -avPurz -e "ssh -vi $HOME/.ssh/for_rsync_to_analysis" $HOME/data tom@gerty:/home/tom/data'
alias transfer_data2='rsync -avPurz -e "ssh -vi $HOME/.ssh/for_rsync_to_analysis" $HOME/data tom@cthulhu:/home/tom/data'
# TODO why does the syntax seem to be different w/o -e? (same paths put data
# inside data)
alias transfer_data3='rsync -avPurz $HOME/data tom@atlas:/home/tom/'

# TODO provide option to specify a subdirectory / automate this whole process
#alias gather_tracking='rsync -avPurz $HOME'

if ! [ -x "$(command -v vi)" ]; then
    alias vi='vim'
fi
# TODO TODO update so that if i give a filename like <fname>:<lineno>, it opens and
# jumps to the lineno (+centers screen)? or are ':' actually a valid part of paths
# somewhere / would it cause other problems?
alias v='vi'
alias sv='sudo vi'

alias nv='nvim'
alias snv='sudo nvim'

# [v]im [p]lugin [i]nstall
alias vpi='vim +PlugInstall +qall'

alias black='black --skip-string-normalization'

alias pylintv='pylint --output-format=colorized --disable=fixme,invalid-name'
alias pylint='pylint --output-format=colorized --disable=fixme,invalid-name,missing-function-docstring,missing-module-docstring'

alias missing-imports='pylint --disable=all --enable=undefined-variable'
alias missing-vars='pylint --disable=all --enable=undefined-variable'
alias unused-imports='pylint --disable=all --enable=unused-import'

# If we make watch an alias to itself, it then we can use aliases after it.
# https://unix.stackexchange.com/questions/25327/watch-command-alias-expansion
# didn't actually work w/ `watch missing-imports hong2p/roi.py`
#alias watch='watch'

# TODO delete if i get watch to work w/ aliases (see above)
alias watch-missing-imports='pylint --disable=all --enable=undefined-variable'
alias watch-unused-imports='pylint --disable=all --enable=unused-import'

# It seems if it was saved w/ a diff version of python or something, nothing is
# printed? kind of odd, considering it worked with 3 and I thought i would have
# saved the temporary mappings I tested it on in 2 (ROS). Syntax for Python 2?
alias pickle='python -mpickle'
alias pickle3='python3 -mpickle'

alias ssid="nmcli -t -f active,ssid dev wifi | egrep '^yes' | cut -d\' -f2"

# TODO TODO try to fix MINGW displaying of python venv in PS1? easy enough
# to be worth it? (for MSYS2 stuff)

alias e='echo'

# Starting vim in insert mode with paste option set.
alias vip="vim +startinsert -c 'set paste'"
alias vp="vip"

# For faster debugging
# -cc enters the first continue command, so script starts without delay.
alias dpy="python -mipdb -cc"
alias dpy2="python2 -mipdb -cc"
alias dpy3="python3 -mipdb -cc"

alias nt="cd /mnt/nas/Tom"
alias mb="cd /mnt/nas/mb_team"
alias mbr="cd /mnt/nas/mb_team/raw_data"
alias mba="cd /mnt/nas/mb_team/analysis_output"
# TODO make aliases like mbr/mba above, but to go to latest fly dir / first of
# latest unanalyzed (mbrl/mbal)

alias dot="cd ~/src/dotfiles && { _git_refresh_filtered; git status; }"
# Not using `do` because that is some other keyword.
alias dt="dot"

# Too easy to tab complete too `script`, which is annoying.
alias scripts="cd ~/src/scripts && git status"
alias scr="scripts"
alias sc="scripts"

alias m='man'
complete -F _complete_alias m

# I currently have this python script under GithubCloner in my ~/src/scripts
# repo, and add it to PATH in the portion of ~/.bashrc that adds ~/src/scripts
# submodules to PATH.
alias githubcloner="githubcloner.py --prefix-mode directory --output-path ."

# TODO TODO does the --include-org-members actually still work? how?
# is output from it and --include-gists included in --echo-urls output?
# (when testing w/ ejhonglab, it at least doesn't seem to be cloning MY
# public stuff...)

# TODO maybe test whether i am a member of this org? or whether i can
# authenticate? and then pass --include-authenticated-repos?
# or maybe just modify githubcloner.py (if this isn't already the default
# behavior) so that it just doesn't include them if the flag is passed and
# we can't authenticate for them?
_pubmsg="Downloading all PUBLIC repos of specified "

# TODO maybe add a flag to not clone forks? or skip if they have under some
# threshold amount of commits on top of upstream?

# TODO TODO adapt githubcloner / make my own tools to keep all of the things
# up-to-date WITHOUT deleting anything (prevent git history from being rewritten
# too / warn / copy if it would be)

# TODO TODO if user following from orgs works, but relies on the "people"
# section of the org page, maybe re-implement in a way that scrapes names and
# emails from commit logs and then tries to find their githubs that way

# TODO TODO TODO go back over what i have downloaded in
# ~/src/github_organizations, and check for missing / incomplete repos
# (even w/o errors printed, some runs definitely had missing stuff.
# see bocklab, for one example.) is threading the issue? pass that CL arg
# w/ value 1, to disable that?

# Based on this answer that says gists can only really be under an organization
# account if they were already under some personal account that got promoted to
# an organization, the --include-gists option should never really matter for
# organizations.
# https://stackoverflow.com/questions/20647454
alias cloneorg="echo \"${_pubmsg}org\"; githubcloner -org"

# TODO maybe just test whether user is among MY_GITHUB_ACCOUNTS, if not
# implementing more general support that would also apply to orgs, as in
# todos above?
alias cloneuser="echo \"${_pubmsg}user\"; githubcloner -u"

# TODO maybe add an alias (or put in my scripts repo?) for what Victor Yarema
# describes here: https://stackoverflow.com/questions/33024085 for displaying
# which step along the rebasing progress you are

# TODO need to update these if i want something that works w/ multiple remotes
# (like origin + upstream) (see open_repo_in_browser above too)
# Uses a script in my scripts repo.
alias gitgit="git remote -v | change_git_auth.py g | xargs git remote set-url origin"
alias githttps="git remote -v | change_git_auth.py h | xargs git remote set-url origin"
alias gitssh="git remote -v | change_git_auth.py s | xargs git remote set-url origin"

# TODO TODO either by default or w/ an alias that adds one letter, add that flag
# to treat all binary files as not matching (to speed up matching in cases where
# most of the data in a directory tree is in binary files...)
# TODO should i just exclude all hidden folders? how?
# TODO factor grep exclude dirs into bash array and expand here (or can i just
# use an env var that grep would use directly? one exist?)

# Need the --color=auto because I don't think aliases can be redefined to extend
# what an alias of the same name defines (otherwise the definition in ~/.bashrc
# that is there by default would add this argument)
alias grep="grep --color=auto --exclude-dir=.direnv --exclude-dir=site-packages --exclude-dir=.git"
alias gr="grep"
# Like -r but also follows symbolic links
alias grr="grep -R"

# TODO TODO TODO write last pattern grepped to a file and then made vim shortcut to read
# that file and go search for that pattern (maybe <leader>n?) (might need to convert the
# search pattern format?)

# TODO add a version of this that only searches files tracked by git
# (to automatically avoid any build artifacts, like python egg stuff, etc)
# Main difference between -r and -R seems to be that -R follows symlinks.
# Using this syntax for multiple exclude-dir b/c it's friendly with grepym.
# TODO kinda want --color=always, but for some reason it seemed to break the actual
# matching in a pipe to a subsequent grep, which is more important than the
# colors... (can i repro?)
# e.g. `grepy --color=always lam | grep -v lambda | wc -l` had the same number of lines
# as without the `| grep -v lambda` part...
alias grepy="grep -R --color=always --include=\*.py --exclude-dir=site-packages --exclude-dir=.eggs --exclude-dir=venv --exclude-dir=build"
alias gpy="grepy"
# This will lookup and use the alias definition above at runtime.
alias grepym="grep_py_in_my_repos.py"
alias gpym='grepym'

# TODO TODO alias to cd to a folder and then vi any .py files 1) w/ prefix of
# foldername or 2) lone .py files

alias dlwebsite="dlwebsite.py"

# sort by mtime (when file contents were changed)
alias lr='ls -ltr'
# sorted by ctime = when inodes changed on disk (NOT when file contents were changed)
alias lc='ls -lcr'

# -A is like -a but doesn't include '.' and '..'. there's an `alias la='ls -A'`
# somewhere (maybe in ~/.bashrc by default?)
alias lra='ls -ltrA'
alias lh='ls -lh'
alias lrh='ls -ltrh'
alias lhr='ls -ltrh'

# TODO how to tell from manual / whatever that setaf 4 is blue tho?  (that + bold do
# currently seem to have same effect as from ls, where that color code can be seen from
# either LS_COLORS or dircolors)
#
# https://stackoverflow.com/questions/4332478
BLACK=$(tput setaf 0)
RED=$(tput setaf 1)
GREEN=$(tput setaf 2)
YELLOW=$(tput setaf 3)
LIME_YELLOW=$(tput setaf 190)
POWDER_BLUE=$(tput setaf 153)
BLUE=$(tput setaf 4)
MAGENTA=$(tput setaf 5)
CYAN=$(tput setaf 6)
WHITE=$(tput setaf 7)
BOLD=$(tput bold)
NORMAL=$(tput sgr0)
BLINK=$(tput blink)
REVERSE=$(tput smso)
UNDERLINE=$(tput smul)

# NOTE: intentionally NOT recursive, at the moment
# TODO also implement a recursive version?
function print_newest_child_file_mtime() {
    local dir_root
    local most_recent_file_mtime_str

    if [ "$#" -eq 0 ]; then
        dir_root="."
    elif [ "$#" -eq 1 ]; then
        # TODO assert it is a directory?
        dir_root=$1
    else
        echo "must only pass at most one directory (default=.)"
        return 1
    fi

    # TODO option to also have a column to show which file was the most recent?

    # TODO need/want any of these options here?
    # (would want to make sure their scope is only this fn, if so)
    # shopt -s globstar
    # shopt -s nullglob
    # shopt -s dotglob
    for curr_dir in ${dir_root}/*/; do
        # NOTE: `stat --format='%y' <file>` produces mtime in format like:
        # 2025-03-17 16:59:16.650714380 -0700
        # the part preceding the offset is consistent w/ `ls -ltr` output (tho in a diff
        # format)

        # TODO just remove `-maxdepth 1` to make recursive?
        # TODO factor out inner part to own fn? or at least format better...
        #
        # awk '{print $1 " " $2}': strips out ' -0700' offset part at end of stat output
        most_recent_file_mtime_str=$(find ${curr_dir} -maxdepth 1 -not -type d -exec stat --format='%y' "{}" \; | sort | tail -n 1 | awk '{print $1 " " $2}')

        # skip if we don't have any files under subdir
        if [ -z "${most_recent_file_mtime_str}" ]; then
            continue
        fi

        # ${most_recent_file_mtime_str:0:-6} to strip the last 6 (of 9) sigfigs that are
        # all fractions of seconds. requires that we have stripped offset part above.
        #
        # ${curr_dir:2:-1} to exclude the leading './' and trailing '/' of each. will
        # err if input too short (but that shouldn't happen).
        #
        # TODO TODO need to change curr_dir stripping to only strip leading two chars if
        # they are './' (which will be case if dir_root=".", but not if a dir passed w/o
        # that)
        #printf '%s\t%s\n' "${most_recent_file_mtime_str:0:-6}" "${BOLD}${BLUE}${curr_dir:2:-1}${NORMAL}"
        printf '%s\t%s\n' "${most_recent_file_mtime_str:0:-6}" "${BOLD}${BLUE}${curr_dir:0:-1}${NORMAL}"

    # sorting by timestamps (second column, with both `column` and `sort` using tab
    # character '\t' as delimiter) (not sure why after changing some of the string
    # processing above, and moving timestamps from 2nd to 1st column, now I get most
    # recent at bottom WITHOUT -r arg to sort)
    done | column -t -s $'\t' | sort -t\t -k1
}
alias newest_child='print_newest_child_file_mtime'

# Since I already have muscle memory for typing 'df -h'
# The goal is just to include the lines for real storage devices (the things I generally
# care about).
alias dfh="df -h | grep -v '/dev/loop' | grep -v 'tmpfs' | grep -v 'udev'"

alias duh="du -h -d 1"
alias duhs="du -h -d 1 | sort -h"
# TODO just change above to functions, and have args threaded thru to `du` (pre pipe to
# `sort -h`), then remove the ones that add `--apparent-size`?
alias duha="du -h -d 1 --apparent-size"
alias duhsa="du -h -d 1 --apparent-size | sort -h"

alias brc="vi ~/.bashrc"
alias br="vi ~/.bashrc"

alias vrc="vi ~/.vimrc"
# vr saved for vagrant reload

alias ba="vi ~/.bash_aliases"

alias mi="vi ~/src/scripts/movein.sh"

alias vars='vi ~/.bash.local'

# [d]isable [c]ustom [e]xcepthook
alias dce="PYMISTAKE_DISABLE=1"

# First part will deactivate conda if it is active, failing silenting if no
# conda. This is because conda can prevent gsettings from being saved, see err:
# "...Using the 'memory' GSettings backend.  Your settings will not be saved or
# shared with other applications."
# TODO close ALL open envs (I think activating a non-base and then something
# else will cause deactivate to essentially pop one off the stack)
# TODO reactivate any closed conda envs after gsettings
# (or since that might impose some lag, at least warn that conda was closed
# IF it was)
# TODO TODO this might not be deactivating correctly...
# (which python changes, but lots of CONDA env vars are still there, and PS1
# does not change. maybe make it also update PS1? do something other than this
# redirect?)
alias gsettings="conda deactivate &> /dev/null; gsettings"

# Pass a PID
alias plin="pstree -l -s -p"

# https://www.cyberciti.biz/faq/how-to-find-my-public-ip-address-from-command-line-on-a-linux/
alias pubip="dig +short myip.opendns.com @resolver1.opendns.com"

# TODO maybe available_space command or something like that to parse
# df -h output (since on stuff using snap, the df -h output is kinda polluted)
# (or just pass diff args to only get parition containing root / home)

# https://stackoverflow.com/questions/4996090
alias R='R --no-save'

alias fvd='cd "${FOUNDRY_VTT_DATA:?}"/Data'

# since generate normalize-audio didn't seem to work on .ogg despite saying it
# should...
alias normalize_foundry_oggs='find "${FOUNDRY_SOUNDS:?}" -name "*.ogg" -type f -exec normalize-ogg {} \;'

# Just to quickly check if internet is working by pinging one of the Google DNS
# servers.
alias p8="ping -c 2 8.8.8.8"

# not sure which of these i want to keep... probably not ALL of them
# `grep http` is just to cut # of lines in two
# Just redirecting stderr to /dev/null to silence the warning about apt not having a
# stable CLI. Could in theory cause problems.
# TODO it's not because i misconfigured my system that i have duplicate ppa entries (on
# blackbox) without the `... | sort -u` part, right (2 consecutive of each)?
# (could also *maybe* replace `apt` w/ `apt-cache` if i want to not silence stderr?)
alias ppalist="apt policy 2>/dev/null | grep ppa | grep http | cut -d' ' -f3 | cut -d'/' -f4,5 | sort -u"
alias ppals='ppalist'
alias ppa='ppa_list'
alias ppas='ppa_list'

# TODO try to include the answer from here: https://askubuntu.com/questions/447129
# ...in a function or something. it lists all packages installed from all PPAs, though
# maybe with *some* cases not handled correctly. or just escape the quotes correctly and
# leave it as an alias. could maybe grep its output to determine what is installed for
# one particular ppa (unless there is a better way?)

# TODO add alias 'manifest' to generate URL that should exist for *.manifest file of
# current ubuntu version (maybe always using the latest Z version, for version X.Y.Z?),
# and open it in a web browser (/ print it to terminal for grepping)?

# NOTE: sometimes it seems this will seem to say something is installed from a
# dependency even if it was (I'm pretty sure) manually installed. Ex: git from the ppa
# on blackbox. It says 'tldr' depends on it (maybe it was installed after?)
alias aw='aptitude why'

# TODO maybe parse output and only print url/line (from the "Version table:") matching
# the "Installed: " version?
# 'apt policy <x>' is useful for finding out which repository package <x> came from.
# https://askubuntu.com/questions/8560
alias ap='apt policy'

# TODO make an alias for this (count_files_in_subdirs or something)
#du -a | cut -d/ -f2 | sort | uniq -c | sort -nr

# TODO TODO maybe also have this detect if it is a tar.bz2 and unzip it if so
# TODO replace verbose output with tqdm-like progress bar? optionally? both,
# ideally...
# TODO TODO TODO test
# TODO TODO TODO fix! seems broken! might have deleted some of my rotation al
# data...
#function bzip2_directory() {
#    # TODO any other tar options i want? (to preserve permissions and times and
#    # stuff) (should do all that by default, but maybe check...)
#    # The f actually needs to come last or it won't work right.
#    bz2_output="$1.tar.bz2"
#    if [ -f "$bz2_output" ]; then
#        echo "$bz2_output already existed"
#        return
#    fi
#    tar -cjvf "$bz2_output" "$1"
#}
#alias bzdir='bzip2_directory'

alias sts='showsync'

# Not that this is exactly same output format as `ifconfig` had, but apparently
# `ifconfig` has long been deprecated in favor of `ip`, so doing this rather than
# installing `net-tools` to delay the inevitable.
# https://askubuntu.com/questions/1031640
# TODO include message warning + saying what we are actually calling?
alias ifconfig='ip -c a'


# For quickly generating prefixes for filenames, e.g.:
# $ echo `ds`out.txt
# 2021-04-25_out.txt
# $ echo `ts`out.txt
# 2021-04-25_200431_out.txt

# The sed command here is just to add a trailing underscore.
# [d]ate [s]tring
alias ds="date --iso-8601 | sed -e 's/$/_&/'"
# Assumes we can rely on the first 19 characters always having what we want, and 'T'
# always being the placeholder between day and hour parts.
# TODO lookup whether there are exceptions to these assumptions.
# Based partially on https://unix.stackexchange.com/questions/120484
# [t]ime [s]tring (/ [s]tamp)
alias ts="date --iso-8601=seconds | cut -c1-19 | sed -e 's/T/_/' -e 's/://g' -e 's/$/_&/'"

# Same as above, but puts output in clipboard.
alias cds='ds | xclip -sel clip && echo "Date prefix in clipboard"'
alias cts='ts | xclip -sel clip && echo "Timestamp prefix in clipboard"'


alias lns="ln -s"

# [c]lip [i]n
alias ci='xclip -sel clip'

# TODO should i also use '-sel clip' here or is that only relevant on input? not clear
# if it ever really matters for me...
# [c]lip [o]ut
alias co='echo "writing clipboard contents"; xclip -o >'


# TODO TODO integrate setup of gnome-terminal Ctrl+a select all shortcut to my other
# shortcut/ui setup scripts. currently i set it manually via: Edit -> Preferences ->
# (on left pane) Shortcuts -> (double?) left click space under "Shortcut Key" column for
# "Edit -> Select All" row
function copy_terminal_contents() {
    # NOTE: requires this shortcut to be set up (currently done manually; see comment
    # above) in gnome-terminal.
    xdotool key Ctrl+a
    xdotool key Ctrl+Shift+c
}
alias csb='echo "copied terminal scrollback to clipboard"; copy_terminal_contents'

# TODO TODO python scripts to parse output to get:
# - the last python traceback (-> also parse file+linenos -> integrate w/ vim somehow?)
# - the last command (command + all output. ignore any empty following prompts.)
# (-> aliases)
function write_terminal_contents() {
    if ! _check_one_nonexistant_arg "$@"; then
        echo "exiting"
        return 1;
    fi
    copy_terminal_contents

    echo "writing terminal scrollback to $1"
    xclip -o > "$1"
}
alias wsb='write_terminal_contents'

alias makej='make -j$(nproc --ignore=2)'
alias mj='makej'

alias md5='md5sum'
alias sha256='sha256sum'


# opens a file in Fiji, and appends current directory before argument so Fiji
# doesn't freak out
function open_in_fiji() {
    if [ $# -eq 0 ]; then
        $HOME/Fiji.app/ImageJ-linux64
    else
        $HOME/Fiji.app/ImageJ-linux64 $(pwd)/$1
    fi
}
alias ij='open_in_fiji'

#AL_ANALYSIS_CONDA_ENV="suite2p"
AL_ANALYSIS_VENV="$HOME/src/al_analysis/venv"

function activate_al_analysis_env() {

    # "if AL_ANALYSIS_VENV is set (to a non-empty str)"
    if [[ ! -z "${AL_ANALYSIS_VENV}" ]]; then

        if [[ ! -z "${AL_ANALYSIS_CONDA_ENV}" ]]; then
            echo 'unset either $AL_ANALYSIS_CONDA_ENV or $AL_ANALYSIS_VENV'
            exit 1
        fi

        if ! [ "${VIRTUAL_ENV}" = "${AL_ANALYSIS_VENV}" ]; then
            # (assuming the *nix activate script location)
            . "${AL_ANALYSIS_VENV}/bin/activate"
        fi

    elif [[ ! -z "${AL_ANALYSIS_CONDA_ENV}" ]]; then

        if ! [ "$CONDA_DEFAULT_ENV" = "$AL_ANALYSIS_CONDA_ENV" ]; then
            conda activate $AL_ANALYSIS_CONDA_ENV
        fi
    else
        echo 'set one of $AL_ANALYSIS_CONDA_ENV or $AL_ANALYSIS_VENV'
        exit 2
    fi
}
# TODO make accept argument + add completion like c1/2/etc if i end up using enough
# Requires hong2p to be setup in current shell environment / python
function 2p() {
    activate_al_analysis_env
    cd "$(hong2p-data)/$1"
}
function 2pr() {
    activate_al_analysis_env
    cd "$(hong2p-raw)/$1"
}
function 2pa() {
    # TODO replace w/ activating my al_analysis venv in the meantime (while the conda
    # env i used to used is still broken...)?
    activate_al_analysis_env
    cd "$(hong2p-analysis)/$1"
}

function print_2pa() {
    if [ -n "$CACHED_HONG2P_ANALYSIS_DIR" ]; then
        echo $CACHED_HONG2P_ANALYSIS_DIR
        return
    fi

    activate_al_analysis_env
    # Saving to environment variable before printing so we can reply faster
    CACHED_HONG2P_ANALYSIS_DIR=$(hong2p-analysis)
    echo $CACHED_HONG2P_ANALYSIS_DIR
}

# TODO what are all of `-o plusdirs -o nospace -S '/'` for again? comment explaining
complete -C "_dir_completion_via_dir_fn hong2p-data" -o plusdirs -o nospace -S '/' 2p
complete -C "_dir_completion_via_dir_fn hong2p-raw" -o plusdirs -o nospace -S '/' 2pr
complete -C "_dir_completion_via_dir_fn hong2p-analysis" -o plusdirs -o nospace -S '/' 2pa
# TODO why does the above work but not this? was trying to not need to conda activate
# first...
#complete -C "_dir_completion_via_dir_fn print_2pa" -o plusdirs -o nospace -S '/' 2pa

function suite2p_combined_view() {
    2pa

    local prefix
    # TODO don't cd via `2pa` above if i want using '.' as an option
    #if [ -z "$1" ]; then
    #    prefix="."
    #else
    #    prefix="$1"
    #fi
    prefix="$1"

    # --statfile only available in my fork
    suite2p --statfile "$prefix/suite2p/combined/stat.npy" &

    # just estimating, but seems fine so far on my home computer
    #local initial_delay_s=3.0
    local initial_delay_s=4.0

    sleep $initial_delay_s

    # re: xdotool's support for delays between keys:
    # https://askubuntu.com/questions/1098762

    # w=mean, r=correlation map, t=max
    # k=color ROIs by correlation w/ selected
    # b=hide "neuropil" trace
    # n=hide "deconv"
    xdotool key r k b n

    # TODO wait for suite2p to be closed before exiting
    # (to preserve blocking behavior suite2p_and_dff relied on to kill image viewer
    # after suite2p was closed)
}
#alias ss='suite2p_combined_view'

function suite2p_and_dff() {
    pkill eog
    pkill suite2p

    # Both ensures an environment is active such that `hong2p-analysis` is defined, and
    # puts us in analysis root.
    2pa

    local analysis_root="$(hong2p-analysis)"
    local cd_dir="$(hong2p-analysis)/$1"
    if ! [ -d "$cd_dir" ]; then
        >&2 echo "$1 not a directory under $analysis_root"
        return 1
    fi

    pushd . > /dev/null
    cd $1

    # TODO replace getcwd() part in here and then remove pushd / cd / popd calls
    # NOTE: this won't be the image w/ the biggest response for reverse order stuff
    highest_concs_mix_svg="$(ls -Art `python -c 'import os; parts = os.getcwd().split("/"); print("/home/tom/src/al_analysis/svg/" + "_".join(parts[5:]))'`/*_trials.svg | tail -n 1)"
    # eog is default image viewer. xdg-open would also open it via eog.
    # calling it w/ eog w/o additional arguments or & blocked tho and i dont want that

    popd > /dev/null

    if [ -f "$highest_concs_mix_svg" ]; then
        xdg-open $highest_concs_mix_svg

        # From output of `wmctrl -l -x` (3rd column)
        #local image_viewer_class="eog.Eog"

        local image_viewer_class="eog"

        # Should be available on the PATH b/c it's in my ~/src/scripts repo
        move_wclass.py $image_viewer_class right

        # TODO maybe a delay here would make it more reliable?

        #sleep 0.5
        sleep 1.0

        # TODO what was this doing again?
        #wmctrl -F -a "$(basename $highest_concs_mix_svg)"

        xdotool key Ctrl+Super+Left
        xdotool key Ctrl+plus
        xdotool key Ctrl+plus

    else
        >&2 echo "$highest_concs_mix_svg not a file!"
    fi

    suite2p_combined_view "$1"

    # for pasting experiment ID into notes about ROIs
    printf "\n- $1:\n  - \n\n" | xclip -sel clip

    # can only restore if i make suite2p_combined_view block until suite2p is closed
    #pkill eog
}
alias sd='suite2p_and_dff'

alias sl="2pa; ls -ltr */*/*/suite2p/combined/iscell.npy | awk '{print \$6, \$7, \$8, \$9}'"


# rs = my rsync alias defined above (rsync -auvP)
# TODO is another --delete<when> option more efficient?
# Going w/ --delete-after for now b/c presumably I have more time to Ctrl-C it if I
# notice something wrong...
# [t]ransfer [d]ata [h]al
alias tdh='rs --delete-after "${HONG2P_DATA:?}"/raw_data/ hal:~/2p_data/raw_data'
# [t]ransfer [d]ata [h]al, [a]ll
alias tdha='tdh; rs --delete-after "${HONG2P_DATA:?}"/analysis_intermediates/ hal:~/2p_data/analysis_intermediates'

# TODO equivalent aliases to above but for transfering to/from USB stick (including
# stimulus files to corresponding directory on NAS) + to dropbox backup folder
# TODO tho maybe prompt to pause syncing before dropbox one?
# TODO + one to transfer to my home computer

# [p]air [g]rids (old name al_analysis was al_pair_grids) (apg is a builtin password
# generator program)
alias pg='cd ~/src/al_analysis; git status'
alias pga="pg; conda activate ${AL_ANALYSIS_CONDA_ENV}"

# using inkscape-trunk now (on 20.04), which is not a snap. snap version sucks
#
# snap install only one i found that could load .dxf files on 18.04
# install via `sudo snap install inkscape`
#alias inkscape='snap run inkscape'

# TODO TODO factor into a fn that does this (w/ deletion behind a prompt) before opening
# the file in vim as normal
# TODO refactor to share the vim-process-finding-part with vim_reptyr
function vim_kill() {
    # TODO check $1 exists
    # TODO check .$1.swp exists
    # TODO check that we have actually matched a process before trying to call kill
    kill $(lsof .$1.swp 2>/dev/null | tail -n 1 | awk '{print $2}')
}
function vim_reptyr() {
    # TODO also check line in /etc/sysctl.d/10-ptrace.conf? or would that also have the
    # effect of setting the value in this file?
    # https://github.com/nelhage/reptyr
    local ptrace_scope_file=/proc/sys/kernel/yama/ptrace_scope

    # TODO err w/ message if this file doesn't exist?
    if [ "1" == "$(cat ${ptrace_scope_file})" ]; then
        sudo sh -c "echo 0 > ${ptrace_scope_file}"
    fi

    # TODO see TODOs in vim_kill, where this was copied from (/ refactor)
    #
    # TODO maybe do w/ `-T  Steal the entire terminal session of the target
    # (experimental)`? maybe don't?. 2023-11-07: think it might have just caused a
    # problem trying to use this?
    #reptyr -T $(lsof .$1.swp 2>/dev/null | tail -n 1 | awk '{print $2}')
    #
    # TODO refactor to share RHS of this w/ vim_kill above?
    reptyr $(lsof .$1.swp 2>/dev/null | tail -n 1 | awk '{print $2}')
}
# TODO TODO also `&& vim $1` / something like that
# TODO update so it also works if called with a relative path that includes a directory,
# e.g. `vk a/b.py`. currently seems to not find process?
# (split $1 and only prepend '.' to final path component)
alias vk='vim_kill'
#
# TODO TODO TODO edit to automatically modify this file if needed (to get reptyr to
# work)
# Unable to attach to pid 1390467: Operation not permitted
# The kernel denied permission while attaching. If your uid matches
# the target's, check the value of /proc/sys/kernel/yama/ptrace_scope.
# For more information, see /etc/sysctl.d/10-ptrace.conf
alias vrp='vim_reptyr'

# TODO what was this for again? add comment explaining.
#
# https://stackoverflow.com/questions/48574100
function toggle_xtrace() {
    case "$-" in
        # TODO comment explaining how this switch statement works
        (*x*) set +o xtrace; echo "command echo (xtrace) OFF";;
        (*) echo "command echo (xtrace) ON"; set -o xtrace;;
    esac
}
alias xt='toggle_xtrace'

alias da='direnv allow'

alias ycm='curr_python_ycm_conf.py'

function cd_to_qmk_keymap() {
    # TODO TODO TODO use hardcoded qmk_firmware path b/c need to activate venv there for
    # any qmk commands to work (at least as installed in linux)

    # TODO NOOP + err msg if any not set
    local qmk_home=$(qmk config user.qmk_home)
    local kb=$(qmk config user.keyboard)
    local km=$(qmk config user.keymap)

    local km_dir="${qmk_home#*=}/keyboards/${kb#*=}/keymaps/${km#*=}"
    cd "$km_dir"
}
alias km='cd_to_qmk_keymap'

alias why='aptitude why'

# TODO maybe rename all to mu*, so i can have mu alone do `mullvad` or `mullvad status`
# if no args?
alias mvc='mullvad connect'
#alias mvd='mullvad disconnect'
alias mvs='mullvad status'
# TODO make it run the get command if no arguments passed, otherwise set
alias mva='mullvad account'

alias mvu='cd ~/src/misc/torrent_vpn_vagrant && vu'

alias t8='traceroute 8.8.8.8'

color_errs()(set -o pipefail;"$@" 2> >(sed $'s,.*,\e[31m&\e[m,'>&2))

# hacky hardcoded versions of similar fns/aliases i intended to have completion for an
# optional arg (but which i think are currently broken) (b/c currently goes to one on
# NAS. need to fix logic in hong2p.util. analysis_intermediates one works)
alias raw_data='cd "${HONG2P_DATA:?}"/raw_data'

# https://unix.stackexchange.com/questions/34248
alias broken-symlinks='find . -xtype l'

# Since I have not so far used any filters other than the default '.', which just
# prints input.
#
# Disabled: this alias breaks any jq call that passes a filter (e.g. `jq -r '.x' f`
# becomes `jq . -r '.x' f`, which treats the filter as a filename). Not currently used.
#alias jq='jq .'
# The 'command' prefix is just to prevent it from using the jq alias above, but also
# unclear on why this seemed needed even with jql defined first, and not sure I've
# always needed stuff like this in similar contexts...
alias jql='command jq length'

# (alias completion only makes sense with the jq alias above enabled)
#complete -F _complete_alias jq

# TODO add alias for recursively (or not) finding oldest / newest file in a directory
# (by mtime at least, maybe also ctime versions?)

# https://unix.stackexchange.com/questions/111899
# to strip color characters when redirecting output a command to a file
# (e.g. `git blame > out`, when blame.coloring = repeatedLines)
alias stripcolors='sed -r "s/\x1B\[([0-9]{1,2}(;[0-9]{1,2})?)?[mGK]//g"'

alias pdb='python -m ipdb -c continue'

alias minus='printf "−" | xclip -sel clip; echo "put − character in clipboard"'

# Claude Code deliberately never saves trust for the home directory itself (saved trust
# would apply to everything under it), so plain `claude` run from ~ asks the trust
# question every launch. For quick general-purpose sessions, start it in ~/claude instead
# (made if needed). Everything else runs the real binary unchanged: any other directory,
# non-interactive use (stdin not a terminal), and calls made from inside a Claude Code
# session (its shell has CLAUDECODE set, and loads this function from a shell snapshot).
# Arguments pass through. `claude` has no completion spec, so none is lost by shadowing.
# Resuming (`-r <id or name>`, `-c`, or the `-r` picker) first goes through
# `claude-sessions resume-guard` (bin/): when that session is still open in another
# terminal or in the background, it offers to show, take over, close or fork it, rather
# than run it twice. It exits 100 when no open session is involved, and claude runs as usual.
# Interactive sessions get CLAUDE_BGT_NOTE, a file of their own for /bgt (the bg-tmux plugin,
# claude_plugins/) to write the session's id to before /bg: once claude exits, if it was
# written, `cbg` respawns and attaches to that background session in tmux.
function claude() {
    if [ -z "$CLAUDECODE" ] && [ -t 0 ] && command -v claude-sessions >/dev/null; then
        local a rc
        for a in "$@"; do
            case "$a" in
                -r|--resume|--resume=*|-c|--continue)
                    claude-sessions resume-guard "$@"
                    rc=$?
                    [ "$rc" -ne 100 ] && return "$rc"
                    break
                    ;;
            esac
        done
    fi
    local note= rc
    if [ -z "$CLAUDECODE" ] && [ -t 0 ]; then
        note=${XDG_RUNTIME_DIR:-/tmp}/claude-bgt-$USER/$$-$RANDOM
    fi
    if [ -z "$CLAUDECODE" ] && [ -t 0 ] && [ "$PWD" -ef "$HOME" ]; then
        if [ ! -d "$HOME/claude" ]; then
            mkdir "$HOME/claude" || return
            echo "Made ~/claude (where \`claude\` runs when started from ~)"
        fi
        # Subshell + exec: claude runs in ~/claude, but this shell stays in ~ afterwards.
        (cd "$HOME/claude" && CLAUDE_BGT_NOTE=$note exec claude "$@")
    else
        CLAUDE_BGT_NOTE=$note command claude "$@"
    fi
    rc=$?
    if [ -n "$note" ] && [ -s "$note" ]; then
        local session_id id i
        session_id=$(<"$note")
        rm -f "$note"
        # (the background session can take a moment to be listed)
        for ((i = 0; i < 20; i++)); do
            id=$(command claude agents --json 2>/dev/null | jq -r --arg s "$session_id" \
                '.[] | select(.kind == "background" and .sessionId == $s) | .id // empty')
            [ -n "$id" ] && break
            sleep 0.5
        done
        if [ -n "$id" ]; then
            cbg "$id"
            return
        fi
        echo "claude: /bgt's session ($session_id) isn't listed in the background, so not attaching" >&2
    fi
    return "$rc"
}

# TODO need anything to preserve completion here (if there even was any)?
alias cconv='claude-conversation'

# Background Claude Code sessions that have exited (whatever their last status) and been
# untouched for 7+ days (id, last status, name): what `claude-prune-stale` removes, which a
# systemd user timer runs daily.
alias claude-stale='claude-prune-stale --dry-run'

# Active Claude Code sessions, interactive and background: id, whether background (and if
# so, whether `claude attach`ed), status and for how long, terminal (an attached client's,
# for a background session), tmux session (if in one), time since anyone typed there, name.
# The id is the first 8 characters of the session ID, which `claude-peek` and `claude -r`
# take; for background sessions it is also what `claude attach` / `stop` / `rm` take. Hosts
# as arguments list theirs over ssh (`claude-list hal atlas`). Plain `claude agents` opens
# the interactive agent view instead of printing them.
function claude-list() {
    claude-sessions list "$@"
}
alias cl='claude-list'

# Read-only look at one session (name or part of one, session ID or prefix, or background
# id), optionally on another host: status, terminal, working directory and git state, and
# its last few turns (`-n` for more, `--full` for nothing shortened).
function claude-peek() {
    claude-sessions peek "$@"
}

# For after /bg in a Claude Code session: `claude respawn` and then `claude attach` that
# background session, in a new tmux session named claude-<id> (attaching to it), or in a
# new window when already in tmux. If that tmux session already exists, just attaches to it.
#
# Args:
#   $1 (optional): the background session's id (or anything else `claude attach` takes).
#       Defaults to the most recently started background session in this directory, else
#       the most recent anywhere.
function cbg() {
    local id=$1 name
    if [ -z "$id" ]; then
        local line
        line=$(command claude agents --json 2>/dev/null | jq -r --arg cwd "$PWD" '
            [.[] | select(.kind == "background")] | sort_by(.startedAt)
            | ((map(select(.cwd == $cwd)) | last) // last)
            | select(. != null) | "\(.id)\t\(.name // "")"')
        if [ -z "$line" ]; then
            echo "cbg: no background Claude Code sessions" >&2
            return 1
        fi
        id=${line%%$'\t'*}
        name=${line#*$'\t'}
        echo "cbg: $id${name:+ ($name)}"
    fi
    local cmd tmux_name
    cmd="claude respawn $(printf %q "$id") && claude attach $(printf %q "$id")"
    # (tmux doesn't allow . or : in session names)
    tmux_name=claude-${id//[.: ]/-}
    if [ -n "$TMUX" ]; then
        tmux new-window -n "$tmux_name" -c "$PWD" && tmux send-keys "$cmd" Enter
    elif tmux has-session -t "=$tmux_name" 2>/dev/null; then
        tmux attach -t "=$tmux_name"
    else
        tmux new-session -d -s "$tmux_name" -c "$PWD" &&
            tmux send-keys -t "=$tmux_name:" "$cmd" Enter &&
            tmux attach -t "=$tmux_name"
    fi
}

# Forwards a port here to one on (or reachable from) a remote host, over ssh, until
# interrupted. E.g. `tunnel bouldermesh 36184` makes a server bouldermesh only listens for
# on its loopback reachable here at localhost:36184. Says when it's forwarding, and saves
# each run that got that far, for `tunnel -r` to run again. Reconnects when dropped, if
# autossh is installed.
#
# Usage: tunnel [<user>@]<host> [<address>] <port> [<local port>]
#        tunnel -r
#
# Args:
#   host: as ssh takes it, so the user defaults to that of the host's entry in
#       ~/.ssh/config, if it has one, else the local user.
#   address: the address the port is bound to, as the remote host sees it (told apart from
#       a port by not being all digits). Defaults to 127.0.0.1.
#   port: the port on the remote host.
#   local port: the port to listen on, on localhost here. Defaults to the remote port.
#   -r: picks a past run (latest first) to run again, with the arrow keys (or j/k) and
#       Enter, or q / Esc / Ctrl-C to quit.
function tunnel() {
    local usage=$'usage: tunnel [<user>@]<host> [<address>] <port> [<local port>]\n'
    usage+='       tunnel -r'
    local hist=${XDG_STATE_HOME:-$HOME/.local/state}/tunnel_history
    case $1 in
        -h|--help)
            echo "$usage"
            return 0
            ;;
        -r)
            if (( $# > 1 )); then
                echo "$usage" >&2
                return 2
            fi
            _tunnel_pick "$hist"
            return
            ;;
    esac
    local host=$1 address=127.0.0.1
    shift
    if [ -n "$1" ] && [[ ! $1 =~ ^[0-9]+$ ]]; then
        address=$1
        shift
    fi
    if [ -z "$host" ] || (( $# < 1 || $# > 2 )); then
        echo "$usage" >&2
        return 2
    fi
    # (a host starting with - would be taken as an option, and the history is split on
    # whitespace)
    if [[ $host == -* || $host =~ [[:space:][:cntrl:]] ]]; then
        echo "tunnel: not a host: $host" >&2
        return 2
    fi
    local port=$1 local_port=${2:-$1} p
    for p in "$port" "$local_port"; do
        if [[ ! $p =~ ^[0-9]+$ ]] || (( p < 1 || p > 65535 )); then
            echo "tunnel: not a port: $p" >&2
            echo "$usage" >&2
            return 2
        fi
    done

    # (an IPv6 address needs brackets in -L)
    local bound=$address
    [[ $bound == *:* && $bound != \[* ]] && bound="[$bound]"

    # (keeping the history to the latest run of each, once it's grown)
    if [ -f "$hist" ] && (( $(wc -l < "$hist") > 1000 )); then
        _tunnel_history "$hist" | tac > "$hist.tmp" && mv -f "$hist.tmp" "$hist"
    fi

    # Run by ssh (in the user's shell) once it's connected and listening on the local port,
    # to say so, and save the run. (% is escaped, as ssh expands e.g. %h in it)
    local entry q_dir q_entry q_hist q_msg cmd
    printf -v entry '%(%s)T %s %s %s %s' -1 "$host" "$address" "$port" "$local_port"
    printf -v q_dir %q "${hist%/*}"
    printf -v q_entry %q "$entry"
    printf -v q_hist %q "$hist"
    printf -v q_msg %q "tunnel: forwarding localhost:$local_port -> $bound:$port on $host (Ctrl+C to stop)"
    cmd="mkdir -p $q_dir && printf '%s\n' $q_entry >> $q_hist; echo $q_msg"

    # (ExitOnForwardFailure, so ssh exits, rather than staying connected and forwarding
    # nothing, if e.g. the local port is taken; keepalives, so a connection the network
    # dropped ends within ~45 s, rather than leaving the port to hang)
    # (-S none: a connection of its own, not one shared with other ssh commands (as
    # ControlMaster sets up), whose ssh would keep forwarding after this one ended, and
    # never runs LocalCommand)
    local -a opts=(-N -S none -o ExitOnForwardFailure=yes -o ServerAliveInterval=15
        -o ServerAliveCountMax=3 -o PermitLocalCommand=yes -o "LocalCommand=${cmd//%/%%}"
        -L "$local_port:$bound:$port")
    if command -v autossh > /dev/null; then
        # autossh connects again whenever ssh ends with an error, except when the first
        # connection does so within 30 s. (-M 0: no monitoring port of its own, relying on
        # the keepalives)
        echo "tunnel: connecting to $host (with autossh, reconnecting if dropped)..."
        autossh -M 0 "${opts[@]}" "$host"
    else
        echo "tunnel: connecting to $host..."
        ssh "${opts[@]}" "$host"
    fi
}

# Prints tunnel's past runs from history file $1, latest first, and only the latest of
# each, as lines of "<when, in seconds since the epoch> <host> <address> <port> <local port>".
function _tunnel_history() {
    tac "$1" 2>/dev/null | sort -s -k1,1nr | awk 'NF == 5 && !seen[$2 " " $3 " " $4 " " $5]++'
}

# For `tunnel -r`: lists the past runs in history file $1, to pick one to run again.
function _tunnel_pick() {
    local hist=$1
    local -a runs labels
    mapfile -t runs < <(_tunnel_history "$hist")
    if (( ${#runs[@]} == 0 )); then
        echo "tunnel: no past runs (saved in $hist once forwarding)" >&2
        return 1
    fi
    if [ ! -t 0 ] || [ ! -t 2 ]; then
        echo "tunnel -r: needs a terminal" >&2
        return 1
    fi

    # (each run as "<how long ago> localhost:<local port> -> <address>:<port> on <host>")
    local now run t host address port local_port ago
    printf -v now '%(%s)T' -1
    for run in "${runs[@]}"; do
        read -r t host address port local_port <<< "$run"
        [[ $address == *:* && $address != \[* ]] && address="[$address]"
        t=$(( now - t ))
        if (( t < 3600 )); then
            ago="$(( t / 60 ))m"
        elif (( t < 86400 )); then
            ago="$(( t / 3600 ))h"
        else
            ago="$(( t / 86400 ))d"
        fi
        printf -v run '%4s  localhost:%-5s -> %s:%s on %s' "$ago" "$local_port" \
            "$address" "$port" "$host"
        labels+=("$run")
    done

    local n=${#runs[@]} sel=0 top=0 rows=$(( ${LINES:-24} - 2 ))
    (( rows > 15 )) && rows=15
    (( rows < 3 )) && rows=3
    (( rows > n )) && rows=$n
    local old_stty old_trap i key rest chosen= quit=
    old_stty=$(stty -g)
    # (so keys pressed between reads aren't echoed)
    stty -echo
    # (so Ctrl-C quits through the cleanup below, rather than leaving the terminal not
    # echoing, and the cursor hidden)
    old_trap=$(trap -p INT)
    trap quit=1 INT
    printf '\e[?25ltunnel: ↑/↓ or j/k to pick, Enter to run, q / Esc / Ctrl-C to quit\n' >&2
    while :; do
        (( sel < top )) && top=$sel
        (( sel >= top + rows )) && top=$(( sel - rows + 1 ))
        for (( i = top; i < top + rows; i++ )); do
            if (( i == sel )); then
                printf '\r\e[K\e[7m> %s\e[m\n' "${labels[i]}" >&2
            else
                printf '\r\e[K  %s\n' "${labels[i]}" >&2
            fi
        done
        # (reading with a timeout, as Ctrl-C only interrupts read in an interactive shell,
        # and its trap only runs between commands. Else, quitting on e.g. EOF.)
        until IFS= read -rsn1 -t 0.1 key; do
            (( $? > 128 )) && [ -z "$quit" ] && continue
            quit=1
            break
        done
        [ -n "$quit" ] && break
        case $key in
            # (Enter)
            '')
                chosen=$sel
                break
                ;;
            q|$'\x04')
                break
                ;;
            k)
                (( sel > 0 )) && sel=$(( sel - 1 ))
                ;;
            j)
                (( sel < n - 1 )) && sel=$(( sel + 1 ))
                ;;
            $'\e')
                # (an arrow key sends Esc then 2 more bytes, all at once)
                rest=
                IFS= read -rsn2 -t 0.05 rest
                case $rest in
                    '[A'|OA)
                        (( sel > 0 )) && sel=$(( sel - 1 ))
                        ;;
                    '[B'|OB)
                        (( sel < n - 1 )) && sel=$(( sel + 1 ))
                        ;;
                    '')
                        break
                        ;;
                esac
                ;;
        esac
        printf '\e[%dA' "$rows" >&2
    done
    # (clearing the list and the line above it)
    printf '\e[%dA\r\e[J\e[?25h' $(( rows + 1 )) >&2
    stty "$old_stty"
    eval "${old_trap:-trap - INT}"
    [ -n "$chosen" ] || return 0

    read -r t host address port local_port <<< "${runs[chosen]}"
    # (the shortest equivalent command, also put in the shell's history, so it can be
    # rerun from there)
    local -a args=("$host")
    [ "$address" != 127.0.0.1 ] && args+=("$address")
    args+=("$port")
    [ "$local_port" != "$port" ] && args+=("$local_port")
    history -s tunnel "${args[@]}"
    echo "\$ tunnel ${args[*]}"
    tunnel "${args[@]}"
}

# Completes tunnel's host, from known hosts and ~/.ssh/config, as for ssh
function _tunnel() {
    (( COMP_CWORD == 1 )) || return 0
    if [[ $2 == -* ]]; then
        mapfile -t COMPREPLY < <(compgen -W '-r -h' -- "$2")
    # (renamed in bash-completion 2.12)
    elif declare -F _comp_complete_known_hosts > /dev/null; then
        _comp_complete_known_hosts "$@"
    elif declare -F _known_hosts > /dev/null; then
        _known_hosts "$@"
    fi
}
complete -F _tunnel tunnel
