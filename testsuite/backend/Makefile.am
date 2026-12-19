##  Makefile.am -- an automake template for Makefile.in file
##  Copyright (C) 2019  Sane Developers.
##
##  This file is part of the "Sane" build infra-structure.  See
##  included LICENSE file for license information.

SUBDIRS =
if WITH_GENESYS_TESTS
SUBDIRS += genesys
endif
if WITH_SP1130N_TESTS
SUBDIRS += sp1130n
endif
DIST_SUBDIRS = genesys sp1130n

check_PROGRAMS = net_test pixma_bjnp_timeout_test
TESTS = $(check_PROGRAMS)

pixma_bjnp_timeout_test_SOURCES = pixma_bjnp_timeout_test.c
pixma_bjnp_timeout_test_CPPFLAGS = $(AM_CPPFLAGS) -I$(top_builddir)/include

net_test_SOURCES = net_test.c
net_test_CPPFLAGS = $(AM_CPPFLAGS) -I$(top_srcdir) -I$(top_srcdir)/include \
	-I$(top_builddir)/include $(AVAHI_CFLAGS)
net_test_LDADD = ../../sanei/libsanei.la ../../lib/liblib.la \
	$(AVAHI_LIBS)

if have_libavahi
if have_libcurl
if have_libxml2
check_PROGRAMS += escl_test

escl_test_SOURCES = escl_test.c
escl_test_CPPFLAGS = $(AM_CPPFLAGS) -I$(top_srcdir) -I$(top_srcdir)/include \
	-I$(top_builddir)/include \
	$(JPEG_CFLAGS) $(PNG_CFLAGS) $(TIFF_CFLAGS) $(POPPLER_GLIB_CFLAGS) \
	$(XML_CFLAGS) $(libcurl_CFLAGS) $(AVAHI_CFLAGS) -DBACKEND_NAME=escl
escl_test_LDADD = ../../backend/libescl.la \
	../../sanei/sanei_init_debug.lo \
	../../sanei/sanei_constrain_value.lo \
	../../sanei/sanei_config.lo \
	$(MATH_LIB) $(libcurl_LIBS) $(XML_LIBS) $(PNG_LIBS) $(JPEG_LIBS) $(TIFF_LIBS) \
	$(POPPLER_GLIB_LIBS) $(AVAHI_LIBS) $(SANEI_THREAD_LIBS)
endif
endif
endif
