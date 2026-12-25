#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
# iig on Linux: the port's SimpleMemberFunctionCast copies a member function pointer into a C function pointer bit by bit.
# On arm64e both are signed, with different constants, so the first call through it faults. Re-sign it instead.
# (Apple's clang uses __builtin_load_member_function_pointer here, which upstream clang does not have.)
import os,subprocess,sys
r=subprocess.run([os.path.join(os.path.dirname(os.path.realpath(__file__)),'iig.real'),*sys.argv[1:]]).returncode
if r: sys.exit(r)
OLD='#define SimpleMemberFunctionCast(cfnty, self, func) ({ union { typeof(func) memfun; cfnty cfun; } pair; pair.memfun = func; pair.cfun; })'
NEW='''#if __has_feature(ptrauth_calls)
#define SimpleMemberFunctionCast(cfnty, self, func) ({ union { typeof(func) memfun; void * raw; cfnty cfun; } pair; pair.memfun = func; \\
    pair.raw = __builtin_ptrauth_auth_and_resign(pair.raw, 0, __builtin_ptrauth_type_discriminator(typeof(func)), 0, __builtin_ptrauth_type_discriminator(cfnty)); pair.cfun; })
#else
'''+OLD+'\n#endif'
if '--impl' in sys.argv:
    p=sys.argv[sys.argv.index('--impl')+1]; s=open(p).read()
    if s.count(OLD)!=1: sys.exit(f'iig wrapper: expected one SimpleMemberFunctionCast fallback in {p}, found {s.count(OLD)}')
    open(p,'w').write(s.replace(OLD,NEW))
